// SensorFusionSubsystem.cpp — unified time-base foundation (Milestone 2 Round 1)
// See header for design basis. Added in parallel; does NOT modify any existing
// domain-internal code.

#include "SensorFusionSubsystem.h"

#include "Engine/World.h"
#include "Engine/Engine.h" // GEngine, bUseFixedFrameRate, FixedFrameRate
#include "HAL/PlatformFilemanager.h"
#include "HAL/FileManager.h"
#include "Misc/Paths.h"
#include "Misc/DateTime.h"
#include "Misc/App.h"

#include "common/AirSimSettings.hpp"
#include "common/Settings.hpp"
#include "common/ClockFactory.hpp"
#include "common/SteppableClock.hpp"
#include "common/common_utils/Utils.hpp"

#include "zmq.h" // libzmq 4.3.6 (URLab third_party)
#include "SensorFusionWaterPressure.h" // Round 4 U5: new sensor (plug-in)

#include "EngineUtils.h" // TActorIterator
#include "api/ApiProvider.hpp"
#include "api/VehicleApiBase.hpp"
#include "api/VehicleSimApiBase.hpp"
#include "PawnSimApi.h"
#include "SimMode/SimModeBase.h"
#include "NedTransform.h"
#include "Vehicles/Rov/RovMuJoCoBridge.h"
#include "MuJoCo/Utils/MjUtils.h"

#include <compiler/disable-ue4-macros.h>
#include "carla/geom/Location.h"
#include "carla/geom/GeoLocation.h"
#include <compiler/enable-ue4-macros.h>

#include <atomic>
#include <memory>

// ---- Round 3: unified AirSim clock (clock takeover) ----
// Replaces the AirSim domain clock (ClockFactory singleton, normally
// SteppableClock with a fixed 20ms step driven by the 3ms async physics loop,
// measured ~2x wall clock) with a clock anchored to the unified clock T_sim at
// every UE frame. Inside a frame it advances with wall time (so AirSim physics
// dt stays at real frame granularity ~3-10 ms, as with a wall clock), and at
// the next frame end it is re-anchored to T_sim. Result: AirSim domain time
// follows T_sim (rate 1.0), not the 2x SteppableClock rate.
namespace
{
class FUnifiedAirSimClock : public msr::airlib::ClockBase
{
public:
    explicit FUnifiedAirSimClock(msr::airlib::TTimePoint startNanos)
        : start_(startNanos)
    {
        base_.store(startNanos);
        wall_.store(msr::airlib::Utils::getTimeSinceEpochNanos());
    }
    msr::airlib::TTimePoint nowNanos() const override
    {
        const msr::airlib::TTimePoint w = msr::airlib::Utils::getTimeSinceEpochNanos();
        const msr::airlib::TTimePoint wb = wall_.load();
        const msr::airlib::TTimePoint b = base_.load();
        return (w > wb) ? (b + (w - wb)) : b;
    }
    msr::airlib::TTimePoint getStart() const override { return start_; }
    // The async physics loop calls step() every iteration; the unified clock
    // is driven by SetAnchor() from the UE frame callback instead, so step()
    // must not advance time.
    msr::airlib::TTimePoint step() override { return nowNanos(); }
    msr::airlib::TTimePoint stepBy(msr::airlib::TTimeDelta) override { return nowNanos(); }
    void SetAnchor(msr::airlib::TTimePoint nanos, msr::airlib::TTimePoint wallNow)
    {
        base_.store(nanos);
        wall_.store(wallNow);
    }

private:
    std::atomic<msr::airlib::TTimePoint> base_;
    std::atomic<msr::airlib::TTimePoint> wall_;
    msr::airlib::TTimePoint start_;
};

std::shared_ptr<FUnifiedAirSimClock> GUnifiedAirClock;
}

// ---- Round 4: plug-in sensors registered via RegisterSensorInstance ----
namespace
{
struct FPluginSensorEntry
{
    FString Name;
    int32 Domain = 0;
    USensorFusionSubsystem::ESensorType Type = USensorFusionSubsystem::Sensor_Generic;
    TSharedPtr<ISensorFusionSensor> Sensor;
};
TArray<FPluginSensorEntry> GPluginSensors;
}

// Carla (available because AirSim module links Carla; include paths provided by
// the project's Carla plugin at compile time)
#include "Carla/Game/CarlaGameInstance.h"
#include "Carla/Game/CarlaEpisode.h"

// URLab / MuJoCo
#include "MuJoCo/Core/AMjManager.h"
#include "MuJoCo/Core/MjPhysicsEngine.h"

void USensorFusionSubsystem::Initialize(FSubsystemCollectionBase& Collection)
{
    Super::Initialize(Collection);

    UWorld* World = GetWorld();
    if (World == nullptr) {
        UE_LOG(LogTemp, Warning, TEXT("SensorFusionSubsystem: no world, disabled"));
        return;
    }
    if (World->WorldType != EWorldType::Game && World->WorldType != EWorldType::PIE) {
        UE_LOG(LogTemp, Log, TEXT("SensorFusionSubsystem: world type %d, skip (editor preview)"), (int32)World->WorldType);
        return;
    }

    // Register end-of-frame sampling. Settings ("SensorFusion" block) are parsed
    // by AirSimSettings AFTER World-subsystem Initialize (e.g. SimWorldGameMode.cpp:926
    // initializeSettings), so enable is attempted lazily on the first frame.
    PostActorTickHandle = FWorldDelegates::OnWorldPostActorTick.AddUObject(
        this, &USensorFusionSubsystem::OnWorldPostActorTick);

    UE_LOG(LogTemp, Log, TEXT("SensorFusionSubsystem: registered (lazy enable on first frame)"));
}

bool USensorFusionSubsystem::TryEnableFromSettings()
{
    if (bEnableAttempted)
        return bEnabled;
    bEnableAttempted = true;

    // Read settings switch: "SensorFusion" block from loaded settings JSON.
    const msr::airlib::Settings& S = msr::airlib::Settings::singleton();
    msr::airlib::Settings SF;
    if (!S.getChild("SensorFusion", SF)) {
        UE_LOG(LogTemp, Log, TEXT("SensorFusionSubsystem: no 'SensorFusion' settings block, disabled"));
        return false;
    }
    bEnabled = SF.getBool("Enabled", false);
    if (!bEnabled) {
        UE_LOG(LogTemp, Log, TEXT("SensorFusionSubsystem: 'SensorFusion.Enabled'=false, disabled (baseline unchanged)"));
        return false;
    }

    FixedStepHz = SF.getInt("FixedStepHz", 50);
    FString LogPathSetting = FString(SF.getString("LogPath", "").c_str());

    // ---- 1. Clock mode ----
    // "realtime" (default): T_sim advances by the real DeltaSeconds each frame;
    //   no frame-rate/step setting is touched (T_sim follows wall clock speed).
    // "fixed": keep Round-2 behavior — UEngine fixed-frame-rate mode
    //   (bUseFixedFrameRate + FixedFrameRate): clamps frame rate by waiting AND
    //   sets DeltaTime = 1/FixedFrameRate (T_sim step constant 20ms).
    // Source evidence: Engine.h:1275/1279 (config UPROPERTY),
    //   UnrealEngine.cpp:2100-2125 (fixed frame rate in the real-time branch),
    //   2207-2236 (SetCurrentTime+SetDeltaTime).
    ClockMode = FString(SF.getString("ClockMode", "realtime").c_str()).ToLower();
    if (ClockMode == TEXT("fixed")) {
        if (GEngine != nullptr) {
            GEngine->bUseFixedFrameRate = true;
            GEngine->FixedFrameRate = (float)FixedStepHz;
            bFixedStepApplied = true;
        }
        else {
            UE_LOG(LogTemp, Error, TEXT("SensorFusionSubsystem: GEngine null, fixed-frame-rate not applied"));
        }
        UE_LOG(LogTemp, Log, TEXT("SensorFusionSubsystem: enabled, clock mode=fixed, fixed frame rate %d Hz (%.6f s)"), FixedStepHz, 1.0f / (float)FixedStepHz);
    }
    else {
        ClockMode = TEXT("realtime");
        UE_LOG(LogTemp, Log, TEXT("SensorFusionSubsystem: enabled, clock mode=realtime (T_sim follows real DeltaSeconds, no frame-rate setting touched)"));
    }

    // ---- 2. Log file ----
    if (LogPathSetting.IsEmpty()) {
        // default: <Project>/Saved/Logs/SensorFusion_<UTC timestamp>.csv
        FString LogsDir = FPaths::ProjectSavedDir() / TEXT("Logs");
        IFileManager::Get().MakeDirectory(*LogsDir, true);
        FString Stamp = FDateTime::UtcNow().ToString(TEXT("%Y%m%d_%H%M%S"));
        LogPath = LogsDir / FString::Printf(TEXT("SensorFusion_%s.csv"), *Stamp);
    }
    else {
        LogPath = LogPathSetting;
    }

    LogFile = IFileManager::Get().CreateFileWriter(*LogPath, EFileWrite::FILEWRITE_AllowRead);
    if (LogFile == nullptr) {
        UE_LOG(LogTemp, Error, TEXT("SensorFusionSubsystem: cannot open log file %s"), *LogPath);
        return false;
    }
    WallStart = FPlatformTime::Seconds(); // wall-clock reference for the wall_s column
    WriteCsvHeader();

    // Optional unified-sample JSONL stream (Round 2 "socket" payload evidence).
    FString SamplePath = LogPath + TEXT(".samples.jsonl");
    SampleFile = IFileManager::Get().CreateFileWriter(*SamplePath, EFileWrite::FILEWRITE_AllowRead);
    if (SampleFile == nullptr) {
        UE_LOG(LogTemp, Warning, TEXT("SensorFusionSubsystem: cannot open sample file %s (continuing)"), *SamplePath);
    }

    // ---- 3. Optional fake sensor (Round 2 socket validation) ----
    // "SensorFusion": { "FakeSensor": true } auto-registers a simulated sensor
    // that advances +1.0 per frame, proving the registration -> unified stream
    // path works end to end. Registration failure must not disable the subsystem.
    if (SF.getBool("FakeSensor", false)) {
        RegisterFakeSensor(TEXT("fake_sensor"));
    }

    // ---- 4. Clock takeover (Round 3) ----
    // "ClockTakeover": true (default) => AirSim domain clock + MuJoCo timestep are
    // taken over so their time follows the unified clock T_sim.
    // false => no takeover (baseline domain clock rates: AirSim ~2x wall, MuJoCo ~0.995x).
    bClockTakeover = SF.getBool("ClockTakeover", true);
    if (bClockTakeover) {
        // AirSim: replace the ClockFactory singleton clock with our T_sim-anchored clock.
        msr::airlib::ClockBase* cur = msr::airlib::ClockFactory::get();
        if (cur != nullptr) {
            const msr::airlib::TTimePoint nowNs = cur->nowNanos();
            AirClockBaseNanos = (double)nowNs;
            AirClockSimAtTakeover = SimTime;
            auto clk = std::make_shared<FUnifiedAirSimClock>(nowNs);
            GUnifiedAirClock = clk;
            msr::airlib::ClockFactory::get(clk);
            bClockTakeoverActive = true;
            UE_LOG(LogTemp, Log, TEXT("SensorFusionSubsystem: AirSim clock takeover installed (base=%.3f s)"), AirClockBaseNanos / 1e9);
        }
        else {
            UE_LOG(LogTemp, Warning, TEXT("SensorFusionSubsystem: AirSim clock takeover skipped (no clock)"));
        }

        // MuJoCo: remember the original timestep; the per-frame callback adjusts it
        // adaptively so that MuJoCo Data->time advances at the T_sim rate.
        AAMjManager* Mgr = AAMjManager::GetManager();
        if (Mgr != nullptr && Mgr->PhysicsEngine != nullptr) {
            mjModel* Model = Mgr->PhysicsEngine->GetModel();
            mjData* Data = Mgr->PhysicsEngine->GetData();
            if (Model != nullptr && Data != nullptr) {
                PrevMjTimestep = (double)Model->opt.timestep;
                MjAnchorTime = (double)Data->time;
                MjAnchorT = SimTime;
                bMjTakeoverActive = true;
                UE_LOG(LogTemp, Log, TEXT("SensorFusionSubsystem: MuJoCo timestep takeover installed (orig dt=%.6f s)"), PrevMjTimestep);
            }
        }
    }
    else {
        UE_LOG(LogTemp, Log, TEXT("SensorFusionSubsystem: clock takeover OFF (baseline domain clock rates)"));
    }

    // ---- 4b. Round 4: ZMQ unified outlet + U5 plug-in sensor (water pressure) ----
    ZmqPort = SF.getInt("ZmqPort", 5560);
    bZmqEnabled = SF.getBool("ZmqEnabled", true);
    InitZmqOutlet();

    // U5 "socket" validation: the new water-pressure sensor (reserved enum 201)
    // is attached through the plug-in registry only — no outlet/framework change.
    if (SF.getBool("WaterPressure", true)) {
        RegisterSensorInstance(TEXT("water_pressure"), 2, Sensor_Reserved_WaterPressure, MakeShared<FSensorFusionWaterPressureSensor>());
    }

    // ---- 5. Round 3: four-domain collectors (settings switches) ----
    bCollectCarla = SF.getBool("CollectCarla", true);
    bCollectAirSim = SF.getBool("CollectAirSim", true);
    bCollectMujoco = SF.getBool("CollectMujoco", true);
    UE_LOG(LogTemp, Log, TEXT("SensorFusionSubsystem: collectors carla=%d airsim=%d mujoco=%d holoocean=unavailable"), bCollectCarla ? 1 : 0, bCollectAirSim ? 1 : 0, bCollectMujoco ? 1 : 0);

    UE_LOG(LogTemp, Log, TEXT("SensorFusionSubsystem: enabled, logging to %s"), *LogPath);
    return true;
}

void USensorFusionSubsystem::Deinitialize()
{
    if (PostActorTickHandle.IsValid()) {
        FWorldDelegates::OnWorldPostActorTick.Remove(PostActorTickHandle);
        PostActorTickHandle.Reset();
    }

    if (LogFile != nullptr) {
        LogFile->Flush();
        delete LogFile;
        LogFile = nullptr;
    }
    if (SampleFile != nullptr) {
        SampleFile->Flush();
        delete SampleFile;
        SampleFile = nullptr;
    }

    // Round 4: close the ZMQ outlet and detach plug-in sensors.
    ShutdownZmqOutlet();
    GPluginSensors.Reset();

    // Only restore frame-rate settings if this subsystem applied them.
    if (bFixedStepApplied) {
        if (GEngine != nullptr)
            GEngine->bUseFixedFrameRate = false;
        bFixedStepApplied = false;
    }

    // Restore clock takeover (Round 3): back to SteppableClock (20 ms default step)
    // and the original MuJoCo timestep.
    if (bClockTakeoverActive) {
        if (GUnifiedAirClock) {
            const msr::airlib::TTimePoint nowNs = GUnifiedAirClock->nowNanos();
            msr::airlib::ClockFactory::get(std::make_shared<msr::airlib::SteppableClock>(
                msr::airlib::SteppableClock::DefaultStepSize, nowNs));
            GUnifiedAirClock.reset();
        }
        bClockTakeoverActive = false;
    }
    if (bMjTakeoverActive) {
        AAMjManager* Mgr = AAMjManager::GetManager();
        if (Mgr != nullptr && Mgr->PhysicsEngine != nullptr) {
            mjModel* Model = Mgr->PhysicsEngine->GetModel();
            if (Model != nullptr && PrevMjTimestep > 0.0)
                Model->opt.timestep = (mjtNum)PrevMjTimestep;
        }
        bMjTakeoverActive = false;
    }

    Super::Deinitialize();
}

void USensorFusionSubsystem::OnWorldPostActorTick(UWorld* World, ELevelTick TickType, float DeltaSeconds)
{
    if (TickType != ELevelTick::LEVELTICK_All)
        return;
    if (World == nullptr)
        return;

    // Lazy enable on first frame: settings are parsed after subsystem Initialize.
    if (!bEnabled) {
        if (!TryEnableFromSettings())
            return;
    }
    if (LogFile == nullptr)
        return;

    // ---- Global simulation clock ----
    uint64 CarlaFrame = 0;
    double CarlaTime = 0.0;
    bool bHaveCarla = TryGetCarlaFrameAndTime(CarlaFrame, CarlaTime);

    GlobalFrame = bHaveCarla ? CarlaFrame : (++SelfFrame);
    // T_sim advances by real elapsed time each frame:
    //  - clock mode "realtime" (default): monotonic wall-clock difference
    //    (FPlatformTime::Seconds() - WallStart) — equivalent to the real
    //    DeltaSeconds, but immune to AWorldSettings::FixupDeltaSeconds clamping
    //    the tick delta (MaxUndilatedFrameTime 0.4s) during startup hitches, which
    //    otherwise makes T_sim fall behind the wall clock and causes the AirSim
    //    clock anchor to jump backwards (negative physics dt => NaN).
    //  - clock mode "fixed": DeltaSeconds = 1/FixedFrameRate (constant 20ms).
    if (ClockMode == TEXT("fixed")) {
        SimTime += (double)DeltaSeconds;
    }
    else {
        SimTime = FPlatformTime::Seconds() - WallStart;
    }

    // ---- Clock takeover updates (Round 3) ----
    // AirSim: re-anchor the unified AirSim clock to T_sim at this frame end.
    if (bClockTakeoverActive && GUnifiedAirClock) {
        const double targetNs = AirClockBaseNanos + (SimTime - AirClockSimAtTakeover) * 1e9;
        const msr::airlib::TTimePoint curNs = GUnifiedAirClock->nowNanos();
        if (targetNs >= (double)curNs) {
            GUnifiedAirClock->SetAnchor((msr::airlib::TTimePoint)targetNs,
                                        msr::airlib::Utils::getTimeSinceEpochNanos());
        }
    }
    // MuJoCo: adaptively adjust m_model->opt.timestep so Data->time advances at the
    // T_sim rate (MuJoCo is real-time paced but its mj_step can't always keep the
    // 2ms target, measured ~0.995x). Adjusted every ~0.5 s of T_sim, clamped +-5%.
    if (bMjTakeoverActive) {
        AAMjManager* Mgr = AAMjManager::GetManager();
        if (Mgr != nullptr && Mgr->PhysicsEngine != nullptr) {
            mjModel* Model = Mgr->PhysicsEngine->GetModel();
            mjData* Data = Mgr->PhysicsEngine->GetData();
            if (Model != nullptr && Data != nullptr && PrevMjTimestep > 0.0) {
                const double dT = SimTime - MjAnchorT;
                if (dT >= 0.5) {
                    const double dMj = (double)Data->time - MjAnchorTime;
                    if (dMj > 1e-6) {
                        const double r = dMj / dT; // MuJoCo rate vs T_sim
                        const double offset = (double)Data->time - SimTime; // <0: behind T_sim
                        // Rate correction + gentle offset recovery: close the gap that
                        // accumulated during startup (MuJoCo starts slowly); bounded by
                        // the +-5% clamp around the original timestep.
                        double newDt = (double)Model->opt.timestep * (dT - offset) / (r * dT);
                        const double lo = PrevMjTimestep * 0.95;
                        const double hi = PrevMjTimestep * 1.05;
                        if (newDt < lo) newDt = lo;
                        if (newDt > hi) newDt = hi;
                        Model->opt.timestep = (mjtNum)newDt;
                    }
                    MjAnchorTime = (double)Data->time;
                    MjAnchorT = SimTime;
                }
            }
        }
    }

    // ---- Sample three domains ----
    float RovX = 0.f, RovY = 0.f, RovZ = 0.f;
    FDomainSample Carla = SampleCarla();
    FDomainSample Air = SampleAirSim();
    FDomainSample Mj = SampleMujoco(RovX, RovY, RovZ);

    // ---- Fake sensor (Round 2 socket validation) ----
    // Known deterministic pattern: advances 1.0 per frame (i.e. 50.0/s at 50 Hz).
    if (bFakeSensorRegistered) {
        FakeSensorValue += 1.0f;

        // Emit a full UnifiedSample (JSON line) to prove the "socket" payload is
        // complete: frame, t_sim, domain, sensor_type, source_time, pose, value.
        FUnifiedSample S;
        S.Frame = GlobalFrame;
        S.TSim = SimTime;
        S.Domain = 2; // MuJoCo-domain placeholder (same as registration domain)
        S.SensorType = Sensor_Generic;
        S.SourceTime = Mj.Valid ? Mj.SourceTime : -1.0;
        S.PosX = RovX;
        S.PosY = RovY;
        S.PosZ = RovZ;
        S.Roll = 0.f;
        S.Pitch = 0.f;
        S.Yaw = 0.f;
        S.Value = FakeSensorValue;
        S.Valid = true;

        // Round 4: route through the unified outlet (JSONL + ZMQ), same as all
        // other samples (previously written to JSONL directly, which bypassed ZMQ).
        EmitUnifiedSample(S);
    }

    // ---- Write one CSV line ----
    WriteCsvLine(SimTime, GlobalFrame, Carla.Valid ? Carla.SourceTime : -1.0, Air.Valid ? Air.SourceTime : -1.0, Mj.Valid ? Mj.SourceTime : -1.0, RovX, RovY, RovZ, bFakeSensorRegistered ? FakeSensorValue : 0.f, FPlatformTime::Seconds() - WallStart);

    // ---- Round 3: four-domain collectors -> unified FUnifiedSample stream ----
    CollectCarlaSamples(GlobalFrame, SimTime, Carla.Valid ? Carla.SourceTime : -1.0);
    CollectAirSimSamples(GlobalFrame, SimTime, Air.Valid ? Air.SourceTime : -1.0);
    CollectMujocoSamples(GlobalFrame, SimTime, Mj.Valid ? Mj.SourceTime : -1.0);
    CollectRovSensorSamples(GlobalFrame, SimTime, Mj.Valid ? Mj.SourceTime : -1.0);

    // ---- Round 4 (U5): plug-in sensor samples (registered via RegisterSensorInstance) ----
    for (const FPluginSensorEntry& E : GPluginSensors) {
        if (!E.Sensor.IsValid())
            continue;
        FUnifiedSample S;
        if (E.Sensor->Sample(S)) {
            S.Frame = GlobalFrame;
            S.TSim = SimTime;
            S.Domain = E.Domain;
            S.SensorType = E.Type;
            EmitUnifiedSample(S);
        }
    }
    if (!bHoloOceanLogged) {
        bHoloOceanLogged = true;
        UE_LOG(LogTemp, Warning, TEXT("SensorFusionSubsystem: HoloOcean collector unavailable (plugin not enabled, no Content/scenario JSON); using local C++ depth sensor (domain 2) as alternative"));
    }

    // M3-R2: drain XPUB subscription messages (late-subscriber detection for 5560)
    DrainZmqSubscriptions();
}

bool USensorFusionSubsystem::TryGetCarlaFrameAndTime(uint64& OutFrame, double& OutElapsed)
{
    UWorld* World = GetWorld();
    if (World == nullptr)
        return false;

    UCarlaGameInstance* GI = Cast<UCarlaGameInstance>(World->GetGameInstance());
    if (GI == nullptr)
        return false;

    UCarlaEpisode* Episode = GI->GetCarlaEpisode();
    if (Episode == nullptr)
        return false;

    // Carla aligns its FrameCounter to UE's GFrameNumber at episode start
    // (CarlaEngine.cpp ResetFrameCounter(GFrameNumber)) and then increments per
    // frame — so GFrameNumber is same-source/aligned with Carla's frame count.
    // (FCarlaEngine::FrameCounter is a non-exported static member; referencing it
    // across module boundaries causes LNK2001 — use GFrameNumber instead.)
    OutFrame = (uint64)GFrameNumber;
    OutElapsed = Episode->GetElapsedGameTime();
    return true;
}

USensorFusionSubsystem::FDomainSample USensorFusionSubsystem::SampleCarla()
{
    FDomainSample S;
    uint64 F = 0;
    double T = 0.0;
    if (TryGetCarlaFrameAndTime(F, T)) {
        S.SourceTime = T; // simulation seconds since episode start
        S.Valid = true;
    }
    return S;
}

USensorFusionSubsystem::FDomainSample USensorFusionSubsystem::SampleAirSim()
{
    FDomainSample S;
    // All SimModes share the singleton ClockFactory. If no SimMode has set up a
    // custom clock yet, ClockFactory::get() returns the default ScalableClock
    // (real-time wall clock). Either way nowNanos() is safe to call.
    if (msr::airlib::ClockFactory::get() != nullptr) {
        const uint64 Nano = msr::airlib::ClockFactory::get()->nowNanos();
        S.SourceTime = (double)Nano / 1e9; // seconds
        S.Valid = true;
    }
    return S;
}

USensorFusionSubsystem::FDomainSample USensorFusionSubsystem::SampleMujoco(float& OutX, float& OutY, float& OutZ)
{
    FDomainSample S;
    OutX = OutY = OutZ = 0.f;
    AAMjManager* Mgr = AAMjManager::GetManager();
    if (Mgr == nullptr || Mgr->PhysicsEngine == nullptr)
        return S;

    mjData* Data = Mgr->PhysicsEngine->GetData();
    if (Data == nullptr)
        return S;

    S.SourceTime = (double)Data->time; // MuJoCo simulation time (s)
    S.Valid = true;

    // ROV body: match by name suffix "rov" (same convention as RovMuJoCoBridge.cpp:119).
    // Cache the body id on first resolution; fall back to body 0 if not found.
    const mjModel* Model = Mgr->PhysicsEngine->GetModel();
    if (RovBodyId < 0) {
        if (Model != nullptr && Model->names != nullptr && Model->name_bodyadr != nullptr) {
            for (int32 i = 0; i < Model->nbody; ++i) {
                const char* Name = Model->names + Model->name_bodyadr[i];
                if (Name != nullptr && FString(UTF8_TO_TCHAR(Name)).EndsWith(TEXT("rov"), ESearchCase::IgnoreCase)) {
                    RovBodyId = i;
                    break;
                }
            }
        }
        if (RovBodyId < 0)
            RovBodyId = 0;
    }

    const int32 NBody = (Model != nullptr) ? Model->nbody : 0;
    const int32 B = (RovBodyId >= 0 && RovBodyId < NBody) ? RovBodyId : 0;
    OutX = (float)Data->xpos[3 * B + 0];
    OutY = (float)Data->xpos[3 * B + 1];
    OutZ = (float)Data->xpos[3 * B + 2];
    return S;
}

// ============================================================================
// Round 3: four-domain collectors -> unified FUnifiedSample JSONL stream
// ============================================================================

void USensorFusionSubsystem::QuatToRpyDeg(const FQuat& Q, float& OutRoll, float& OutPitch, float& OutYaw)
{
    const FVector E = Q.Rotator().Euler(); // (Roll, Pitch, Yaw) degrees
    OutRoll = (float)E.X;
    OutPitch = (float)E.Y;
    OutYaw = (float)E.Z;
}

void USensorFusionSubsystem::EmitUnifiedSample(const FUnifiedSample& S)
{
    if (SampleFile == nullptr && ZmqSock == nullptr)
        return;

    char Extra[256];
    Extra[0] = '\0';
    if (S.ExtraCount > 0) {
        int32 Off = 0;
        Off += FCStringAnsi::Snprintf(Extra + Off, sizeof(Extra) - Off, ",\"extra\":[");
        for (int32 i = 0; i < S.ExtraCount && i < 6; ++i)
            Off += FCStringAnsi::Snprintf(Extra + Off, sizeof(Extra) - Off, "%s%.6g", i ? "," : "", S.Extra[i]);
        Off += FCStringAnsi::Snprintf(Extra + Off, sizeof(Extra) - Off, "]");
    }

    // t_wall = sender wall-clock epoch seconds (same format in JSONL and ZMQ;
    // used by the subscriber to measure end-to-end latency).
    const double WallEpoch = (double)msr::airlib::Utils::getTimeSinceEpochNanos() / 1e9;

    char Line[1200];
    const int32 N = FCStringAnsi::Snprintf(Line, sizeof(Line), "{\"frame\":%llu,\"t_sim\":%.6f,\"t_wall\":%.6f,\"domain\":%d,\"sensor_type\":%d,"
                                                               "\"source_time\":%.6f,\"pos\":[%.4f,%.4f,%.4f],"
                                                               "\"rot\":[%.3f,%.3f,%.3f],\"value\":%.4f,\"valid\":%s%s}\n",
                                           (unsigned long long)S.Frame,
                                           S.TSim,
                                           WallEpoch,
                                           S.Domain,
                                           (int32)S.SensorType,
                                           S.SourceTime,
                                           S.PosX,
                                           S.PosY,
                                           S.PosZ,
                                           S.Roll,
                                           S.Pitch,
                                           S.Yaw,
                                           S.Value,
                                           S.Valid ? "true" : "false",
                                           Extra);
    if (N <= 0)
        return;
    if (SampleFile != nullptr)
        SampleFile->Serialize((void*)Line, (int64)N);
    PublishZmq(Line, N - 1); // ZMQ payload = JSON without the trailing newline
}

void USensorFusionSubsystem::InitZmqOutlet()
{
    if (ZmqSock != nullptr)
        return;
    if (!bZmqEnabled) {
        UE_LOG(LogTemp, Log, TEXT("SensorFusionSubsystem: ZMQ outlet disabled by settings (ZmqEnabled=false)"));
        return;
    }
    ZmqCtx = zmq_ctx_new();
    if (ZmqCtx == nullptr) {
        UE_LOG(LogTemp, Warning, TEXT("SensorFusionSubsystem: ZMQ context failed (errno=%d); outlet disabled"), zmq_errno());
        return;
    }
    // M3-R2: XPUB (wire-compatible with PUB) so subscription messages can be
    // observed for late-subscriber last-value recovery.
    ZmqSock = zmq_socket(ZmqCtx, ZMQ_XPUB);
    if (ZmqSock == nullptr) {
        UE_LOG(LogTemp, Warning, TEXT("SensorFusionSubsystem: ZMQ PUB socket failed (errno=%d); outlet disabled"), zmq_errno());
        zmq_ctx_term(ZmqCtx);
        ZmqCtx = nullptr;
        return;
    }
    int Linger = 0;
    zmq_setsockopt(ZmqSock, ZMQ_LINGER, &Linger, sizeof(Linger));
    int XpubVerbose = 1; // M3-R2: report every subscription (incl. duplicate topic)
    zmq_setsockopt(ZmqSock, ZMQ_XPUB_VERBOSE, &XpubVerbose, sizeof(XpubVerbose));
    int SndHwm = 2000;
    zmq_setsockopt(ZmqSock, ZMQ_SNDHWM, &SndHwm, sizeof(SndHwm));
    const FString Endpoint = FString::Printf(TEXT("tcp://*:%d"), ZmqPort);
    if (zmq_bind(ZmqSock, TCHAR_TO_UTF8(*Endpoint)) != 0) {
        UE_LOG(LogTemp, Warning, TEXT("SensorFusionSubsystem: ZMQ bind %s failed (errno=%d); outlet disabled"), *Endpoint, zmq_errno());
        zmq_close(ZmqSock);
        ZmqSock = nullptr;
        zmq_ctx_term(ZmqCtx);
        ZmqCtx = nullptr;
        return;
    }
    UE_LOG(LogTemp, Log, TEXT("SensorFusionSubsystem: ZMQ PUB outlet bound to %s (non-blocking, drop on EAGAIN)"), *Endpoint);
}

void USensorFusionSubsystem::ShutdownZmqOutlet()
{
    if (ZmqSock != nullptr) {
        zmq_close(ZmqSock);
        ZmqSock = nullptr;
    }
    if (ZmqCtx != nullptr) {
        zmq_ctx_term(ZmqCtx);
        ZmqCtx = nullptr;
    }
    if (ZmqSent > 0 || ZmqDropped > 0) {
        UE_LOG(LogTemp, Log, TEXT("SensorFusionSubsystem: ZMQ outlet closed (sent=%lld dropped=%lld)"), (long long)ZmqSent, (long long)ZmqDropped);
    }
}

void USensorFusionSubsystem::PublishZmq(const char* Data, int32 Len)
{
    if (ZmqSock == nullptr || Data == nullptr || Len <= 0)
        return;
    // Non-blocking publish: never wait on slow/absent subscribers; drop on EAGAIN.
    const int rc = zmq_send(ZmqSock, Data, (size_t)Len, ZMQ_DONTWAIT);
    if (rc < 0)
        ++ZmqDropped;
    else
        ++ZmqSent;
}

// ---- M3-R2: minimal wiring for the comms bus (5560 unified outlet) ----
void USensorFusionSubsystem::DrainZmqSubscriptions()
{
    if (ZmqSock == nullptr)
        return;
    char Buf[256];
    for (;;) {
        const int n = zmq_recv(ZmqSock, Buf, sizeof(Buf), ZMQ_DONTWAIT);
        if (n <= 0)
            break;
        // XPUB subscription message: first byte 1 = subscribe, 0 = unsubscribe
        if (Buf[0] == 1)
            ++ZmqNewSubscribers;
    }
}

bool USensorFusionSubsystem::PublishUnifiedRecord(const char* Data, int32 Len)
{
    if (ZmqSock == nullptr || Data == nullptr || Len <= 0)
        return false;
    PublishZmq(Data, Len);
    return true;
}

int32 USensorFusionSubsystem::ConsumeNewZmqSubscribers()
{
    const int32 N = (int32)ZmqNewSubscribers;
    ZmqNewSubscribers = 0;
    return N;
}

void USensorFusionSubsystem::EnsureVehicleApis()
{
    if (DroneApi != nullptr && RovApi != nullptr)
        return;
    UWorld* World = GetWorld();
    if (World == nullptr)
        return;

    for (TActorIterator<ASimModeBase> It(World); It; ++It) {
        ASimModeBase* SimMode = *It;
        if (SimMode == nullptr)
            continue;
        msr::airlib::ApiProvider* Prov = SimMode->getApiProvider();
        if (Prov == nullptr)
            continue;
        const auto& VehMap = Prov->getVehicleApis().getMap();
        for (const auto& Pair : VehMap) {
            const std::string& Name = Pair.first;
            if (Name.empty())
                continue;
            msr::airlib::VehicleApiBase* VApi = Pair.second;
            msr::airlib::VehicleSimApiBase* VSim = Prov->getVehicleSimApi(Name);
            const bool bIsRov = (Name.find("ov") != std::string::npos); // "Rov..." / "ROV..."
            if (bIsRov) {
                if (RovApi == nullptr) {
                    RovApi = VApi;
                    RovSimApi = VSim;
                }
            }
            else {
                if (DroneApi == nullptr) {
                    DroneApi = VApi;
                    DroneSimApi = VSim;
                }
            }
        }
    }
}

void USensorFusionSubsystem::CollectCarlaSamples(uint64 Frame, double TSim, double SourceTime)
{
    if (!bCollectCarla)
        return;
    UWorld* World = GetWorld();
    if (World == nullptr)
        return;
    UCarlaGameInstance* GI = Cast<UCarlaGameInstance>(World->GetGameInstance());
    if (GI == nullptr)
        return;
    UCarlaEpisode* Episode = GI->GetCarlaEpisode();
    if (Episode == nullptr)
        return;

    // First Carla vehicle actor (spawned by the session script) = Carla ground truth.
    FCarlaActor* Vehicle = nullptr;
    for (const auto& Pair : Episode->GetActorRegistry()) {
        FCarlaActor* A = Pair.Value.Get();
        if (A != nullptr && A->GetActorType() == FCarlaActor::ActorType::Vehicle) {
            Vehicle = A;
            break;
        }
    }
    if (Vehicle == nullptr)
        return;
    AActor* VActor = Vehicle->GetActor();
    if (VActor == nullptr)
        return;

    // NOTE: FCarlaActor::GetActorGlobalLocation()/GetActorGlobalTransform() are not
    // exported from the Carla module (LNK2001), so read the UE actor transform.
    const FVector Loc = VActor->GetActorLocation(); // UE cm
    const FTransform Xf = VActor->GetActorTransform();

    // ---- Carla vehicle ground truth (UE world, m / deg) ----
    {
        FUnifiedSample S;
        S.Frame = Frame;
        S.TSim = TSim;
        S.Domain = 0;
        S.SensorType = Sensor_TruthPose;
        S.SourceTime = SourceTime;
        S.PosX = (float)(Loc.X / 100.0);
        S.PosY = (float)(Loc.Y / 100.0);
        S.PosZ = (float)(Loc.Z / 100.0);
        QuatToRpyDeg(Xf.GetRotation(), S.Roll, S.Pitch, S.Yaw);
        S.Value = 0.f;
        S.Valid = true;
        EmitUnifiedSample(S);
    }

    // ---- Carla GNSS ----
    // Same projection the Carla GNSS sensor uses (Carla/Sensor/GnssSensor.cpp:48:
    // CurrentGeoProjection.TransformToGeoLocation(Location), projection from
    // UCarlaEpisode::GetGeoProjection()). Default GNSS noise std = 0 (GNSS sensor
    // definition recommends 0.0), so this equals the noiseless sensor output.
    {
        carla::geom::Location CLocation((float)Loc.X, (float)Loc.Y, (float)Loc.Z);
        const carla::geom::GeoLocation Geo = Episode->GetGeoProjection().TransformToGeoLocation(CLocation);
        FUnifiedSample S;
        S.Frame = Frame;
        S.TSim = TSim;
        S.Domain = 0;
        S.SensorType = Sensor_Gnss;
        S.SourceTime = SourceTime;
        S.PosX = (float)(Loc.X / 100.0);
        S.PosY = (float)(Loc.Y / 100.0);
        S.PosZ = (float)(Loc.Z / 100.0);
        S.Value = (float)Geo.altitude;
        S.Extra[0] = (float)Geo.latitude;
        S.Extra[1] = (float)Geo.longitude;
        S.Extra[2] = (float)Geo.altitude;
        S.ExtraCount = 3;
        S.Valid = true;
        EmitUnifiedSample(S);
    }
}

void USensorFusionSubsystem::CollectAirSimSamples(uint64 Frame, double TSim, double SourceTime)
{
    if (!bCollectAirSim)
        return;
    EnsureVehicleApis();
    using namespace msr::airlib;

    // ---- Drone ground-truth pose: AirSim kinematics (local NED) -> UE via NedTransform ----
    VehicleSimApiBase* VSim = (VehicleSimApiBase*)DroneSimApi;
    if (VSim != nullptr) {
        const Kinematics::State* K = VSim->getGroundTruthKinematics();
        const PawnSimApi* PS = static_cast<const PawnSimApi*>(VSim);
        if (K != nullptr && PS != nullptr) {
            const NedTransform& Ned = PS->getNedTransform();
            const FVector P = Ned.fromLocalNed(K->pose.position); // UE cm
            const FQuat Q = Ned.fromNed(K->pose.orientation);
            FUnifiedSample S;
            S.Frame = Frame;
            S.TSim = TSim;
            S.Domain = 1;
            S.SensorType = Sensor_TruthPose;
            S.SourceTime = SourceTime;
            S.PosX = (float)(P.X / 100.0);
            S.PosY = (float)(P.Y / 100.0);
            S.PosZ = (float)(P.Z / 100.0);
            QuatToRpyDeg(Q, S.Roll, S.Pitch, S.Yaw);
            // Raw local-NED position kept in extra (double-computation check of the
            // NedTransform conversion: UE = f(NED) must be a constant offset + axis flip).
            S.Extra[0] = (float)K->pose.position.x();
            S.Extra[1] = (float)K->pose.position.y();
            S.Extra[2] = (float)K->pose.position.z();
            S.ExtraCount = 3;
            S.Valid = true;
            EmitUnifiedSample(S);
        }
    }

    VehicleApiBase* VApi = (VehicleApiBase*)DroneApi;
    if (VApi == nullptr)
        return;

    // ---- Drone sensors (exception-isolated per sensor) ----
    try {
        const ImuBase::Output& Imu = VApi->getImuData("imu");
        FUnifiedSample S;
        S.Frame = Frame;
        S.TSim = TSim;
        S.Domain = 1;
        S.SensorType = Sensor_Imu;
        S.SourceTime = SourceTime;
        S.Extra[0] = (float)Imu.linear_acceleration.x();
        S.Extra[1] = (float)Imu.linear_acceleration.y();
        S.Extra[2] = (float)Imu.linear_acceleration.z();
        S.Extra[3] = (float)Imu.angular_velocity.x();
        S.Extra[4] = (float)Imu.angular_velocity.y();
        S.Extra[5] = (float)Imu.angular_velocity.z();
        S.ExtraCount = 6;
        S.Value = (float)Imu.linear_acceleration.z();
        S.Valid = true;
        EmitUnifiedSample(S);
    }
    catch (...) {
    }

    try {
        const GpsBase::Output& Gps = VApi->getGpsData("gps");
        FUnifiedSample S;
        S.Frame = Frame;
        S.TSim = TSim;
        S.Domain = 1;
        S.SensorType = Sensor_Gps;
        S.SourceTime = SourceTime;
        S.Value = (float)Gps.gnss.geo_point.altitude;
        S.Extra[0] = (float)Gps.gnss.geo_point.latitude;
        S.Extra[1] = (float)Gps.gnss.geo_point.longitude;
        S.Extra[2] = (float)Gps.gnss.geo_point.altitude;
        S.Extra[3] = (float)Gps.gnss.velocity.x();
        S.Extra[4] = (float)Gps.gnss.velocity.y();
        S.Extra[5] = (float)Gps.gnss.velocity.z();
        S.ExtraCount = 6;
        S.Valid = Gps.is_valid;
        EmitUnifiedSample(S);
    }
    catch (...) {
    }

    try {
        const BarometerBase::Output& Baro = VApi->getBarometerData("barometer");
        FUnifiedSample S;
        S.Frame = Frame;
        S.TSim = TSim;
        S.Domain = 1;
        S.SensorType = Sensor_Barometer;
        S.SourceTime = SourceTime;
        S.Value = (float)Baro.altitude;
        S.Extra[0] = (float)Baro.altitude;
        S.Extra[1] = (float)Baro.pressure;
        S.Extra[2] = (float)Baro.qnh;
        S.ExtraCount = 3;
        S.Valid = true;
        EmitUnifiedSample(S);
    }
    catch (...) {
    }
}

void USensorFusionSubsystem::CollectMujocoSamples(uint64 Frame, double TSim, double SourceTime)
{
    if (!bCollectMujoco)
        return;
    AAMjManager* Mgr = AAMjManager::GetManager();
    if (Mgr == nullptr || Mgr->PhysicsEngine == nullptr)
        return;
    mjModel* Model = Mgr->PhysicsEngine->GetModel();
    mjData* Data = Mgr->PhysicsEngine->GetData();
    if (Model == nullptr || Data == nullptr)
        return;
    if (RovBodyId < 0 || RovBodyId >= Model->nbody)
        return; // resolved by SampleMujoco earlier this frame

    const int32 B = RovBodyId;

    // Bridge WorldOffset / WaterSurfaceZ (defaults 0 / -2.0 m)
    FVector WorldOffset = FVector::ZeroVector;
    float WaterSurfaceZ = -2.0f;
    {
        UWorld* World = GetWorld();
        if (World != nullptr) {
            for (TActorIterator<AActor> It(World); It; ++It) {
                if (URovMuJoCoBridge* Bridge = It->FindComponentByClass<URovMuJoCoBridge>()) {
                    WorldOffset = Bridge->WorldOffset;
                    WaterSurfaceZ = Bridge->WaterSurfaceZ;
                    break;
                }
            }
        }
    }

    // ---- MuJoCo ROV ground truth: xpos/xquat -> UE world (cm->m, degrees) ----
    const FVector P = MjUtils::MjToUEPosition(&Data->xpos[3 * B]) + WorldOffset; // UE cm
    const FQuat Q = MjUtils::MjToUERotation(&Data->xquat[4 * B]);
    {
        FUnifiedSample S;
        S.Frame = Frame;
        S.TSim = TSim;
        S.Domain = 2;
        S.SensorType = Sensor_TruthPose;
        S.SourceTime = SourceTime;
        S.PosX = (float)(P.X / 100.0);
        S.PosY = (float)(P.Y / 100.0);
        S.PosZ = (float)(P.Z / 100.0);
        QuatToRpyDeg(Q, S.Roll, S.Pitch, S.Yaw);
        S.Extra[0] = (float)Data->xpos[3 * B + 0];
        S.Extra[1] = (float)Data->xpos[3 * B + 1];
        S.Extra[2] = (float)Data->xpos[3 * B + 2];
        S.ExtraCount = 3;
        S.Valid = true;
        EmitUnifiedSample(S);
    }

    // ---- Local C++ depth sensor (HoloOcean alternative): depth below water surface ----
    {
        const float ZMeters = (float)Data->xpos[3 * B + 2]; // MuJoCo z (m, +up)
        FUnifiedSample S;
        S.Frame = Frame;
        S.TSim = TSim;
        S.Domain = 2;
        S.SensorType = Sensor_Depth;
        S.SourceTime = SourceTime;
        S.PosX = (float)(P.X / 100.0);
        S.PosY = (float)(P.Y / 100.0);
        S.PosZ = (float)(P.Z / 100.0);
        S.Value = WaterSurfaceZ - ZMeters; // meters below surface
        S.Extra[0] = ZMeters;
        S.Extra[1] = WaterSurfaceZ;
        S.ExtraCount = 2;
        S.Valid = true;
        EmitUnifiedSample(S);
    }
}

void USensorFusionSubsystem::CollectRovSensorSamples(uint64 Frame, double TSim, double SourceTime)
{
    if (!bCollectMujoco)
        return;
    EnsureVehicleApis();
    using namespace msr::airlib;

    // ---- AirSim ROV external pose (what API clients see: simGetVehiclePose -> getPose()) ----
    // NOTE: getGroundTruthKinematics() is NOT updated for the ROV vehicle (it is a
    // separate kinematics object, ~zero); getPose() reads the pawn's actual UE
    // transform -> local NED, which is what API clients receive.
    VehicleSimApiBase* VSim = (VehicleSimApiBase*)RovSimApi;
    if (VSim != nullptr) {
        const Pose P0 = VSim->getPose();
        const PawnSimApi* PS = static_cast<const PawnSimApi*>(VSim);
        if (PS != nullptr) {
            const NedTransform& Ned = PS->getNedTransform();
            const FVector P = Ned.fromLocalNed(P0.position);
            const FQuat Q = Ned.fromNed(P0.orientation);
            FUnifiedSample S;
            S.Frame = Frame;
            S.TSim = TSim;
            S.Domain = 1;
            S.SensorType = Sensor_RovPose;
            S.SourceTime = SourceTime;
            S.PosX = (float)(P.X / 100.0);
            S.PosY = (float)(P.Y / 100.0);
            S.PosZ = (float)(P.Z / 100.0);
            QuatToRpyDeg(Q, S.Roll, S.Pitch, S.Yaw);
            S.Extra[0] = (float)P0.position.x();
            S.Extra[1] = (float)P0.position.y();
            S.Extra[2] = (float)P0.position.z();
            S.ExtraCount = 3;
            S.Valid = true;
            EmitUnifiedSample(S);
        }
    }

    VehicleApiBase* VApi = (VehicleApiBase*)RovApi;
    if (VApi == nullptr)
        return;

    try {
        const ImuBase::Output& Imu = VApi->getImuData("imu");
        FUnifiedSample S;
        S.Frame = Frame;
        S.TSim = TSim;
        S.Domain = 2;
        S.SensorType = Sensor_Imu;
        S.SourceTime = SourceTime;
        S.Extra[0] = (float)Imu.linear_acceleration.x();
        S.Extra[1] = (float)Imu.linear_acceleration.y();
        S.Extra[2] = (float)Imu.linear_acceleration.z();
        S.Extra[3] = (float)Imu.angular_velocity.x();
        S.Extra[4] = (float)Imu.angular_velocity.y();
        S.Extra[5] = (float)Imu.angular_velocity.z();
        S.ExtraCount = 6;
        S.Value = (float)Imu.linear_acceleration.z();
        S.Valid = true;
        EmitUnifiedSample(S);
    }
    catch (...) {
    }

    try {
        const BarometerBase::Output& Baro = VApi->getBarometerData("barometer");
        FUnifiedSample S;
        S.Frame = Frame;
        S.TSim = TSim;
        S.Domain = 2;
        S.SensorType = Sensor_Barometer;
        S.SourceTime = SourceTime;
        S.Value = (float)Baro.altitude;
        S.Extra[0] = (float)Baro.altitude;
        S.Extra[1] = (float)Baro.pressure;
        S.Extra[2] = (float)Baro.qnh;
        S.ExtraCount = 3;
        S.Valid = true;
        EmitUnifiedSample(S);
    }
    catch (...) {
    }

    try {
        const DistanceSensorData& Dist = VApi->getDistanceSensorData("downward_sonar");
        FUnifiedSample S;
        S.Frame = Frame;
        S.TSim = TSim;
        S.Domain = 2;
        S.SensorType = Sensor_Distance;
        S.SourceTime = SourceTime;
        S.Value = (float)Dist.distance;
        S.Extra[0] = (float)Dist.distance;
        S.Extra[1] = (float)Dist.min_distance;
        S.Extra[2] = (float)Dist.max_distance;
        S.ExtraCount = 3;
        S.Valid = true;
        EmitUnifiedSample(S);
    }
    catch (...) {
    }
}

void USensorFusionSubsystem::WriteCsvHeader()
{
    if (LogFile == nullptr)
        return;
    const char* Header =
        "frame,t_sim,carla_time_s,airsim_time_s,mujoco_time_s,rov_x,rov_y,rov_z,fake_sensor,wall_s\n";
    LogFile->Serialize((void*)Header, (int64)FCStringAnsi::Strlen(Header));
}

void USensorFusionSubsystem::WriteCsvLine(
    double TSim, uint64 Frame,
    double CarlaTime, double AirSimTime, double MujocoTime,
    float RovX, float RovY, float RovZ, float FakeValue, double WallS)
{
    if (LogFile == nullptr)
        return;

    char Buf[512];
    int32 N = FCStringAnsi::Snprintf(
        Buf, sizeof(Buf), "%llu,%.6f,%.6f,%.9f,%.6f,%.3f,%.3f,%.3f,%.3f,%.6f\n", (unsigned long long)Frame, TSim, CarlaTime, AirSimTime, MujocoTime, RovX, RovY, RovZ, FakeValue, WallS);
    if (N > 0)
        LogFile->Serialize((void*)Buf, (int64)N);
}

bool USensorFusionSubsystem::RegisterSensor(
    const FString& SensorName, int32 Domain, ESensorType Type)
{
    if (SensorName.IsEmpty())
        return false;
    // Exception isolation: registration must never disturb existing streams.
    // Duplicate names are rejected (keep registry deterministic).
    if (RegisteredSensorNames.Contains(SensorName)) {
        UE_LOG(LogTemp, Warning, TEXT("SensorFusion: sensor '%s' already registered"), *SensorName);
        return false;
    }
    RegisteredSensorNames.Add(SensorName);
    RegisteredSensorDomains.Add(Domain);
    RegisteredSensorTypes.Add(Type);
    UE_LOG(LogTemp, Log, TEXT("SensorFusion: sensor '%s' registered (domain=%d type=%d)"), *SensorName, Domain, (int32)Type);
    return true;
}

bool USensorFusionSubsystem::RegisterFakeSensor(const FString& SensorName)
{
    if (!RegisterSensor(SensorName, 2 /* MuJoCo-domain placeholder */, Sensor_Generic))
        return false;
    bFakeSensorRegistered = true;
    FakeSensorValue = 0.f;
    UE_LOG(LogTemp, Log, TEXT("SensorFusion: FAKE sensor '%s' active (advances +1.0/frame)"), *SensorName);
    return true;
}

bool USensorFusionSubsystem::RegisterSensorInstance(
    const FString& SensorName, int32 Domain, ESensorType Type,
    TSharedPtr<ISensorFusionSensor> Sensor)
{
    if (SensorName.IsEmpty() || !Sensor.IsValid())
        return false;
    if (!RegisterSensor(SensorName, Domain, Type))
        return false;
    FPluginSensorEntry E;
    E.Name = SensorName;
    E.Domain = Domain;
    E.Type = Type;
    E.Sensor = Sensor;
    GPluginSensors.Add(E);
    UE_LOG(LogTemp, Log, TEXT("SensorFusion: plug-in sensor '%s' attached (domain=%d type=%d)"), *SensorName, Domain, (int32)Type);
    return true;
}