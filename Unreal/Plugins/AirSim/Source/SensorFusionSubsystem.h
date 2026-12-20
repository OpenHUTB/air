// SensorFusionSubsystem.h — unified time-base foundation (Milestone 2 Round 1)
//
// UWorldSubsystem that:
//   1. Maintains a global simulation clock: frame number (aligned with Carla's
//      FCarlaEngine::FrameCounter when available) + T_sim (accumulated per frame,
//      constant 20ms under fixed step).
//   2. Optionally enables UE fixed-step (FApp::SetBenchmarking/SetFixedDeltaTime)
//      driven by a settings switch (default OFF — disabled behavior identical to
//      current baseline).
//   3. Samples the three domains (Carla / AirSim / MuJoCo-URLab) at end-of-frame
//      (OnWorldPostActorTick, same point as Carla's OnPostTick), logging one
//      structured CSV line per frame with frame + T_sim + per-domain source_time.
//
// Design basis: E:\Projects\underwater\hutb_3788_milestone2_design_2026-12-16.md
//   §三 (time base), §4.4 (end-of-frame sampling point), §八 round 1.
// Placement: air repo AirSim module (already depends on Carla + URLab), added
// in parallel — does NOT modify any existing domain-internal code.

#pragma once

#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"

#include "SensorFusionSubsystem.generated.h"

/**
 * USensorFusionSubsystem
 *
 * Global unified time base for the three-domain (Carla / AirSim / MuJoCo-URLab)
 * simulation. Enabled via settings.json:
 *
 *   "SensorFusion": {
 *     "Enabled": true,          // default false; OFF => identical baseline behavior
 *     "ClockMode": "realtime",  // default "realtime": T_sim advances by real DeltaSeconds
 *                               //   (no frame-rate/step setting touched);
 *                               // "fixed": keep Round-2 fixed-frame-rate mode (20ms/step)
 *     "FixedStepHz": 50,        // used only in "fixed" mode
 *     "FakeSensor": false,      // optional: register a fake sensor (+1.0 per frame)
 *     "LogPath": ""             // empty => <Project>/Saved/Logs/SensorFusion_<timestamp>.csv
 *   }
 *
 * OFF (default) => no fixed step is applied, no delegate registered, no log file,
 * no behavior change vs. current baseline.
 */
class ISensorFusionSensor;

UCLASS()
class AIRSIM_API USensorFusionSubsystem : public UWorldSubsystem
{
    GENERATED_BODY()

public:
    virtual void Initialize(FSubsystemCollectionBase& Collection) override;
    virtual void Deinitialize() override;

    // Global frame number: Carla FCarlaEngine::GetFrameCounter() when the Carla
    // engine is available; otherwise a self-maintained counter.
    uint64 GetGlobalFrame() const { return GlobalFrame; }

    // Global simulation seconds (T_sim), accumulated per frame by DeltaSeconds.
    double GetSimTime() const { return SimTime; }

    // Whether the subsystem is enabled (settings switch).
    bool IsEnabled() const { return bEnabled; }

    // ---- "Socket" (U5): unified sensor registry ----
    // Sensor type enumeration. Existing three-domain sensors map onto 0..3;
    // reserved slots for future sensors (downward sonar, water pressure,
    // optical modem, USBL) are explicitly reserved and must not collide.
    enum ESensorType : int32
    {
        // Domain-level sample types (Round 1 CSV columns)
        Sensor_Carla = 0, // Carla domain time sample (domain marker)
        Sensor_AirSim = 1, // AirSim domain time sample
        Sensor_MuJoCo = 2, // MuJoCo/URLab domain time sample
        Sensor_RovPose = 3, // ROV pose from MuJoCo (x,y,z in UE world meters)

        // Round 3: per-sensor sample kinds (domain carried separately in Domain)
        Sensor_TruthPose = 10, // ground-truth pose (UE world, m/deg)
        Sensor_Imu = 11, // IMU (accel/gyro/orientation)
        Sensor_Gps = 12, // GPS (lat/lon/alt + velocity)
        Sensor_Barometer = 13, // barometer (altitude/pressure)
        Sensor_Magnetometer = 14, // magnetometer
        Sensor_Distance = 15, // distance / sonar sensor
        Sensor_Gnss = 16, // Carla GNSS (lat/lon/alt)
        Sensor_Depth = 17, // local depth below water surface (local C++ sensor)

        // Generic placeholder sensor types (Round 2 "socket"; real sensors later)
        Sensor_Generic = 100,

        // Reserved expansion slots (U5): values must not collide with the above.
        Sensor_Reserved_DownwardSonar = 200, // reserved: down-looking sonar / USS
        Sensor_Reserved_WaterPressure = 201, // reserved: water pressure/depth
        Sensor_Reserved_OpticalModem = 202, // reserved: optical modem (cross-domain link)
        Sensor_Reserved_USBL = 203, // reserved: ultra-short baseline
        Sensor_Reserved_Count = 204 // sentinel (reserved range end)
    };

    // Unified sample: the uniform "socket" payload every registered sensor emits.
    struct FUnifiedSample
    {
        uint64 Frame = 0; // global frame number
        double TSim = 0.0; // global simulation seconds (T_sim)
        int32 Domain = 0; // domain id (0=Carla,1=AirSim,2=MuJoCo,3=HoloOcean)
        ESensorType SensorType = Sensor_Generic; // sensor type (see enum)
        double SourceTime = 0.0; // domain-internal original time (s)
        // Vehicle pose in UE world coordinates (meters / degrees)
        float PosX = 0.f, PosY = 0.f, PosZ = 0.f;
        float Roll = 0.f, Pitch = 0.f, Yaw = 0.f;
        // Numeric payload: primary scalar (Value) + extensible vector payload
        // (Extra[0..ExtraCount-1], e.g. IMU ax/ay/az/gx/gy/gz, GPS lat/lon/alt).
        float Value = 0.f;
        float Extra[6] = { 0.f, 0.f, 0.f, 0.f, 0.f, 0.f };
        int32 ExtraCount = 0;
        bool Valid = false;
    };

    // Register a sensor; returns false on failure (registration must never
    // affect existing domain-independent operation — exception isolation).
    bool RegisterSensor(const FString& SensorName, int32 Domain, ESensorType Type);

    // Round 4 (U5): register a plug-in sensor instance. The framework calls
    // Sample() once per frame and emits the sample through the same outlet
    // (JSONL + ZMQ). Adding a new sensor needs only its implementation file and
    // this registration call — no changes to the outlet/collector framework.
    bool RegisterSensorInstance(const FString& SensorName, int32 Domain, ESensorType Type,
                                TSharedPtr<ISensorFusionSensor> Sensor);

    // Simulated ("fake") sensor for round-2 validation: produces a known value
    // every frame so it can be verified to appear in the unified log stream.
    bool RegisterFakeSensor(const FString& SensorName);

    // ---- M3-R2: minimal wiring for the comms bus (5560 unified outlet) ----
    // Publish an already-serialized JSON record (no trailing newline) on the ZMQ
    // unified outlet (5560). Does not touch the CSV/sample stream.
    bool PublishUnifiedRecord(const char* Data, int32 Len);
    // New 5560 subscribers observed via XPUB subscription messages since the last
    // call (counter is reset). Used for last-value recovery of late subscribers.
    int32 ConsumeNewZmqSubscribers();

private:
    // One-time enable: reads the "SensorFusion" settings block and, if Enabled,
    // applies fixed step, opens the log, and returns true. Called lazily on the
    // first frame callback (settings are parsed by AirSimSettings after World
    // subsystem Initialize, e.g. SimWorldGameMode.cpp:926).
    bool TryEnableFromSettings();

    void OnWorldPostActorTick(UWorld* World, ELevelTick TickType, float DeltaSeconds);
    void WriteCsvHeader();
    void WriteCsvLine(double TSim, uint64 Frame, double CarlaTime, double AirSimTime,
                      double MujocoTime, float RovX, float RovY, float RovZ,
                      float FakeValue, double WallS);

    // Sampled source times (seconds in a common scale where possible; raw value kept).
    // per-domain "latest value" summary kept per frame.
    struct FDomainSample
    {
        double SourceTime = 0.0; // converted to seconds
        bool Valid = false;
    };

    FDomainSample SampleCarla();
    FDomainSample SampleAirSim();
    FDomainSample SampleMujoco(float& OutRovX, float& OutRovY, float& OutRovZ);

    bool TryGetCarlaFrameAndTime(uint64& OutFrame, double& OutElapsedGameTime);

    // ---- Round 3: four-domain collectors -> unified FUnifiedSample stream ----
    void EmitUnifiedSample(const FUnifiedSample& S);
    void EnsureVehicleApis();
    void CollectCarlaSamples(uint64 Frame, double TSim, double SourceTime);
    void CollectAirSimSamples(uint64 Frame, double TSim, double SourceTime);
    void CollectMujocoSamples(uint64 Frame, double TSim, double SourceTime);
    void CollectRovSensorSamples(uint64 Frame, double TSim, double SourceTime);
    static void QuatToRpyDeg(const FQuat& Q, float& OutRoll, float& OutPitch, float& OutYaw);

private:
    bool bEnabled = false;
    bool bFixedStepApplied = false;
    int32 FixedStepHz = 50;
    FString ClockMode = TEXT("realtime"); // "realtime" (default) | "fixed"
    FString LogPath;

    uint64 GlobalFrame = 0;
    double SimTime = 0.0;
    double WallStart = 0.0; // FPlatformTime::Seconds() at enable (for wall_s column)

    FDelegateHandle PostActorTickHandle;
    FArchive* LogFile = nullptr;
    FArchive* SampleFile = nullptr; // UnifiedSample JSONL stream (Round 2 socket)

    bool bEnableAttempted = false; // one-time lazy enable attempt
    int32 RovBodyId = -1; // cached MuJoCo body id for the ROV (suffix "rov")
    // self-counter used only when Carla's FrameCounter is unavailable
    uint64 SelfFrame = 0;

    // ---- Round 2 "socket" state ----
    // Registered sensors (name -> category used for CSV extra column).
    TArray<FString> RegisteredSensorNames;
    TArray<int32> RegisteredSensorDomains;
    TArray<ESensorType> RegisteredSensorTypes;
    // Fake sensor output value (advances by a known pattern each frame).
    float FakeSensorValue = 0.f;
    bool bFakeSensorRegistered = false;

    // ---- Round 3 (clock takeover) state ----
    bool bClockTakeover = true; // settings SensorFusion.ClockTakeover (default true)
    bool bClockTakeoverActive = false; // AirSim clock takeover installed
    bool bMjTakeoverActive = false; // MuJoCo timestep takeover installed
    double AirClockBaseNanos = 0.0; // AirSim clock nowNanos() at takeover
    double AirClockSimAtTakeover = 0.0; // SimTime at takeover
    double PrevMjTimestep = 0.0; // MuJoCo model timestep before takeover (restore)
    double MjAnchorTime = 0.0; // MuJoCo Data->time at last rate-adjust anchor
    double MjAnchorT = 0.0; // T_sim at last rate-adjust anchor

    // ---- Round 3 (four-domain collectors) state ----
    // Settings SensorFusion.Collect{Carla,AirSim,Mujoco} (default true) — used for
    // the isolation test (disable one collector => others unaffected).
    bool bCollectCarla = true;
    bool bCollectAirSim = true;
    bool bCollectMujoco = true;
    bool bHoloOceanLogged = false; // blocker reported once
    // Cached AirSim vehicle API pointers (opaque here; typed in the .cpp).
    void* DroneApi = nullptr; // msr::airlib::VehicleApiBase* (drone)
    void* RovApi = nullptr; // msr::airlib::VehicleApiBase* (ROV)
    void* DroneSimApi = nullptr; // msr::airlib::VehicleSimApiBase*
    void* RovSimApi = nullptr; // msr::airlib::VehicleSimApiBase*

    // ---- Round 4 (ZMQ unified outlet) state ----
    bool bZmqEnabled = true; // settings SensorFusion.ZmqEnabled (default true)
    int32 ZmqPort = 5560; // settings SensorFusion.ZmqPort (default 5560)
    void* ZmqCtx = nullptr; // zmq_ctx_t*
    void* ZmqSock = nullptr; // zmq_socket (ZMQ_XPUB since M3-R2; was ZMQ_PUB)
    int64 ZmqSent = 0; // messages sent OK
    int64 ZmqDropped = 0; // send failures (ZMQ_DONTWAIT -> EAGAIN etc.)
    int64 ZmqNewSubscribers = 0; // M3-R2: XPUB subscribe messages observed
    bool bZmqInitLogged = false;
    void InitZmqOutlet();
    void ShutdownZmqOutlet();
    void PublishZmq(const char* Data, int32 Len);
    void DrainZmqSubscriptions(); // M3-R2: XPUB subscription drain (late 5560 subscribers)
};

// Round 4 (U5): plug-in sensor interface ("socket"). A new sensor implements
// Sample() (fills source_time/pos/rot/value/extra/valid; frame/t_sim/domain/
// sensor_type are filled by the framework from the registration) and registers
// via USensorFusionSubsystem::RegisterSensorInstance().
class ISensorFusionSensor
{
public:
    virtual ~ISensorFusionSensor() {}
    virtual bool Sample(USensorFusionSubsystem::FUnifiedSample& Out) = 0;
};