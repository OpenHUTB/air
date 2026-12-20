// SensorFusionComms.cpp — Milestone 3: in-process vehicle-to-vehicle message bus
//   M3-R1: message model + in-process bus
//   M3-R2: 5561 gateway (ZMQ ROUTER/DEALER) + merge into the 5560 unified stream

#include "SensorFusionComms.h"
#include "SensorFusionSubsystem.h"

#include "Engine/World.h"
#include "HAL/FileManager.h"
#include "Misc/Paths.h"
#include "Misc/DateTime.h"
#include "Dom/JsonObject.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonWriter.h"
#include "Serialization/JsonSerializer.h"

#include "zmq.h" // libzmq 4.3.6 (URLab third_party)

#include "common/Settings.hpp"
#include "common/AirSimSettings.hpp"
#include "common/common_utils/Utils.hpp"

namespace
{
FString CommsEscapeJson(const FString& In)
{
    FString Out;
    Out.Reserve(In.Len() + 8);
    for (int32 i = 0; i < In.Len(); ++i) {
        const TCHAR C = In[i];
        if (C == TEXT('"'))
            Out += TEXT("\\\"");
        else if (C == TEXT('\\'))
            Out += TEXT("\\\\");
        else if (C == TEXT('\n'))
            Out += TEXT("\\n");
        else if (C == TEXT('\r'))
            Out += TEXT("\\r");
        else if (C == TEXT('\t'))
            Out += TEXT("\\t");
        else
            Out.AppendChar(C);
    }
    return Out;
}
}

void USensorFusionCommsSubsystem::Initialize(FSubsystemCollectionBase& Collection)
{
    Super::Initialize(Collection);

    UWorld* World = GetWorld();
    if (World == nullptr)
        return;
    if (World->WorldType != EWorldType::Game && World->WorldType != EWorldType::PIE)
        return;

    // Settings ("SensorFusion" block) are parsed by AirSimSettings AFTER World-subsystem
    // Initialize, so enable is attempted lazily on the first frame (same as SensorFusionSubsystem).
    PostActorTickHandle = FWorldDelegates::OnWorldPostActorTick.AddUObject(
        this, &USensorFusionCommsSubsystem::OnWorldPostActorTick);

    UE_LOG(LogTemp, Log, TEXT("SensorFusionComms: registered (lazy enable on first frame)"));
}

void USensorFusionCommsSubsystem::Deinitialize()
{
    ShutdownGateway();
    if (PostActorTickHandle.IsValid()) {
        FWorldDelegates::OnWorldPostActorTick.Remove(PostActorTickHandle);
        PostActorTickHandle.Reset();
    }
    if (CommsLogFile != nullptr) {
        CommsLogFile->Flush();
        delete CommsLogFile;
        CommsLogFile = nullptr;
    }
    if (bCommsEnabled)
        LogCounters(TEXT("closed"));

    Super::Deinitialize();
}

bool USensorFusionCommsSubsystem::TryEnableFromSettings()
{
    if (bEnableAttempted)
        return bCommsEnabled;

    const msr::airlib::Settings& S = msr::airlib::Settings::singleton();
    msr::airlib::Settings SF;
    if (!S.getChild("SensorFusion", SF)) {
        UE_LOG(LogTemp, Log, TEXT("SensorFusionComms: no 'SensorFusion' settings block, disabled"));
        bEnableAttempted = true;
        return false;
    }
    msr::airlib::Settings C;
    if (!SF.getChild("Comms", C)) {
        UE_LOG(LogTemp, Log, TEXT("SensorFusionComms: no 'SensorFusion.Comms' settings block, disabled"));
        bEnableAttempted = true;
        return false;
    }
    if (!C.getBool("Enabled", false)) {
        UE_LOG(LogTemp, Log, TEXT("SensorFusionComms: 'SensorFusion.Comms.Enabled'=false, disabled (baseline unchanged)"));
        bEnableAttempted = true;
        return false;
    }

    // SensorFusion (the unified time base) is a prerequisite for T_sim / frame.
    // Its lazy enable runs in its own OnWorldPostActorTick callback, which may come
    // after ours on the first frame -> if not enabled yet, retry on the next frame.
    UWorld* World = GetWorld();
    USensorFusionSubsystem* SFSub = (World != nullptr) ? World->GetSubsystem<USensorFusionSubsystem>() : nullptr;
    if (SFSub == nullptr || !SFSub->IsEnabled()) {
        return false;
    }

    bCommsEnabled = true;

    MaxQueue = C.getInt("MaxQueue", 1024);
    if (MaxQueue < 1)
        MaxQueue = 1;
    InboxCapacity = C.getInt("InboxCapacity", 1024);
    if (InboxCapacity < 1)
        InboxCapacity = 1;
    bLatched = C.getBool("Latched", true);
    bSelfTest = C.getBool("SelfTest", false);
    SelfTestBurst = C.getInt("SelfTestBurst", 0);
    SelfTestDelayFrames = C.getInt("SelfTestDelayFrames", 30);
    bGatewayEnabled = C.getBool("GatewayEnabled", false);
    GatewayPort = C.getInt("GatewayPort", 5561);
    if (GatewayPort < 1 || GatewayPort > 65535)
        GatewayPort = 5561;
    GatewayMaxPayload = C.getInt("GatewayMaxPayload", 65536);
    if (GatewayMaxPayload < 16)
        GatewayMaxPayload = 16;
    bGatewayAllowAnySender = C.getBool("GatewayAllowAnySender", false); // M3-R3

    FString LogPathSetting = FString(C.getString("LogPath", "").c_str());
    if (LogPathSetting.IsEmpty()) {
        FString LogsDir = FPaths::ProjectSavedDir() / TEXT("Logs");
        IFileManager::Get().MakeDirectory(*LogsDir, true);
        FString Stamp = FDateTime::UtcNow().ToString(TEXT("%Y%m%d_%H%M%S"));
        CommsLogPath = LogsDir / FString::Printf(TEXT("SensorFusionComms_%s.jsonl"), *Stamp);
    }
    else {
        CommsLogPath = LogPathSetting;
    }
    CommsLogFile = IFileManager::Get().CreateFileWriter(*CommsLogPath, EFileWrite::FILEWRITE_AllowRead);
    if (CommsLogFile == nullptr)
        UE_LOG(LogTemp, Warning, TEXT("SensorFusionComms: cannot open comms log %s (continuing without file)"), *CommsLogPath);

    EnableFrame = SFSub->GetGlobalFrame();
    SelfTestPhase = 0;
    RegisterEndpointsFromSettings();
    if (bGatewayEnabled)
        InitGateway();

    UE_LOG(LogTemp, Log, TEXT("SensorFusionComms: enabled (maxQueue=%d inboxCapacity=%d latched=%d selfTest=%d log=%s)"), MaxQueue, InboxCapacity, bLatched ? 1 : 0, bSelfTest ? 1 : 0, *CommsLogPath);
    bEnableAttempted = true;
    return true;
}

void USensorFusionCommsSubsystem::RegisterEndpointsFromSettings()
{
    const auto& Vehicles = msr::airlib::AirSimSettings::singleton().vehicles;
    for (const auto& Pair : Vehicles) {
        const std::string& NameStd = Pair.first;
        if (NameStd.empty())
            continue;
        int32 Domain = Comms_Air;
        if (Pair.second != nullptr) {
            const FString VT = FString(Pair.second->vehicle_type.c_str()).ToLower();
            if (VT.Contains(TEXT("rov")))
                Domain = Comms_Sea;
            else if (VT.Contains(TEXT("car")))
                Domain = Comms_Ground;
        }
        RegisterEndpoint(FString(NameStd.c_str()), Domain);
    }
}

void USensorFusionCommsSubsystem::OnWorldPostActorTick(UWorld* World, ELevelTick TickType, float DeltaSeconds)
{
    if (TickType != ELevelTick::LEVELTICK_All || World == nullptr)
        return;
    if (!bEnableAttempted)
        TryEnableFromSettings();
    if (!bCommsEnabled)
        return;

    USensorFusionSubsystem* SF = World->GetSubsystem<USensorFusionSubsystem>();
    if (SF == nullptr || !SF->IsEnabled())
        return;
    CurrentTSim = SF->GetSimTime();
    CurrentFrame = SF->GetGlobalFrame();

    if (bSelfTest)
        SelfTestSend();
    PollGateway(); // M3-R2: inbound 5561 -> validate -> SendMessage (same frame)
    DispatchFrame();
    GwFlushReplies(); // M3-R2: acks/errors/forwards/snapshots after dispatch
    CheckUnifiedSubscribers(); // M3-R2: 5560 late-subscriber last-value snapshot
    if (bSelfTest)
        SelfTestVerify();
}

USensorFusionCommsSubsystem::FEndpoint* USensorFusionCommsSubsystem::FindEndpoint(const FString& Name)
{
    for (FEndpoint& E : Endpoints) {
        if (E.Name == Name)
            return &E;
    }
    return nullptr;
}

const USensorFusionCommsSubsystem::FEndpoint* USensorFusionCommsSubsystem::FindEndpoint(const FString& Name) const
{
    for (const FEndpoint& E : Endpoints) {
        if (E.Name == Name)
            return &E;
    }
    return nullptr;
}

FString USensorFusionCommsSubsystem::MakeKey(const FString& Sender, int32 MsgType)
{
    return Sender + TEXT("|") + FString::FromInt(MsgType);
}

bool USensorFusionCommsSubsystem::IsValidMessageType(int32 MsgType)
{
    if (MsgType >= Comms_PoseShare && MsgType <= Comms_VehicleStatus)
        return true;
    if (MsgType >= Comms_Reserved_First && MsgType <= Comms_Reserved_Last)
        return true;
    return MsgType >= Comms_User_First;
}

bool USensorFusionCommsSubsystem::IsValidJsonObject(const FString& Text)
{
    if (Text.IsEmpty())
        return false;
    TSharedPtr<FJsonObject> Obj;
    TSharedRef<TJsonReader<>> Reader = TJsonReaderFactory<>::Create(Text);
    return FJsonSerializer::Deserialize(Reader, Obj) && Obj.IsValid();
}

bool USensorFusionCommsSubsystem::RegisterEndpoint(const FString& Name, int32 Domain)
{
    if (Name.IsEmpty())
        return false;
    if (FindEndpoint(Name) != nullptr) {
        UE_LOG(LogTemp, Warning, TEXT("SensorFusionComms: endpoint '%s' already registered"), *Name);
        return false;
    }
    FEndpoint E;
    E.Name = Name;
    E.Domain = Domain;
    Endpoints.Add(E);
    UE_LOG(LogTemp, Log, TEXT("SensorFusionComms: endpoint '%s' registered (domain=%d)"), *Name, Domain);

    // last-value cache: deliver cached latched values to a late-registered endpoint
    if (bLatched && Latched.Num() > 0) {
        FEndpoint* Ep = FindEndpoint(Name);
        for (const auto& KV : Latched) {
            if (!KV.Value.Valid)
                continue;
            if (Ep->Inbox.Num() >= InboxCapacity) {
                Ep->Inbox.RemoveAt(0);
                ++Counters.Dropped;
                continue;
            }
            Ep->Inbox.Add(KV.Value.Envelope);
            ++Counters.Received;
            WriteRecvRecord(KV.Value.Envelope, Name, false, true);
        }
    }
    return true;
}

uint32 USensorFusionCommsSubsystem::SendMessage(const FString& Sender, const FString& Receiver, int32 MsgType, const FString& PayloadJson)
{
    if (!bCommsEnabled) {
        LastSendReject = TEXT("comms_disabled");
        return 0;
    }

    USensorFusionSubsystem* SF = (GetWorld() != nullptr) ? GetWorld()->GetSubsystem<USensorFusionSubsystem>() : nullptr;
    const double TSim = (SF != nullptr) ? SF->GetSimTime() : 0.0;
    const uint64 Frame = (SF != nullptr) ? SF->GetGlobalFrame() : 0;

    if (!IsValidMessageType(MsgType)) {
        ++Counters.Invalid;
        LastSendReject = TEXT("unknown_type");
        WriteInvalidRecord(TEXT("unknown_type"), MsgType, Sender, Receiver);
        UE_LOG(LogTemp, Warning, TEXT("SensorFusionComms: send rejected: unknown msg_type %d (sender=%s)"), MsgType, *Sender);
        return 0;
    }
    if (FindEndpoint(Sender) == nullptr) {
        ++Counters.Invalid;
        LastSendReject = TEXT("unknown_sender");
        WriteInvalidRecord(TEXT("unknown_sender"), MsgType, Sender, Receiver);
        UE_LOG(LogTemp, Warning, TEXT("SensorFusionComms: send rejected: unknown sender '%s'"), *Sender);
        return 0;
    }
    if (!IsValidJsonObject(PayloadJson)) {
        ++Counters.Invalid;
        LastSendReject = TEXT("invalid_payload");
        WriteInvalidRecord(TEXT("invalid_payload"), MsgType, Sender, Receiver);
        UE_LOG(LogTemp, Warning, TEXT("SensorFusionComms: send rejected: invalid payload JSON (sender=%s type=%d)"), *Sender, MsgType);
        return 0;
    }
    if (Pending.Num() >= MaxQueue) {
        ++Counters.Dropped;
        LastSendReject = TEXT("queue_full");
        WriteDropRecord(TEXT("queue_full"), MsgType, Sender, Receiver, TSim, Frame);
        return 0;
    }

    LastSendReject.Reset();

    FCommsEnvelope Env;
    Env.MsgType = MsgType;
    Env.Sender = Sender;
    Env.Receiver = Receiver;
    Env.TSim = TSim;
    Env.Frame = Frame;
    uint32& Next = NextSeq.FindOrAdd(MakeKey(Sender, MsgType));
    Next += 1;
    Env.Seq = Next;
    Env.Payload = PayloadJson;
    Env.TWall = (double)msr::airlib::Utils::getTimeSinceEpochNanos() / 1e9;
    Env.ReplyTo = 0;
    Env.Ver = 1;

    Pending.Add(Env);
    ++Counters.Sent;
    WriteSendRecord(Env);
    return Env.Seq;
}

int32 USensorFusionCommsSubsystem::DrainInbox(const FString& EndpointName, TArray<FCommsEnvelope>& OutMessages)
{
    FEndpoint* E = FindEndpoint(EndpointName);
    if (E == nullptr)
        return 0;
    const int32 N = E->Inbox.Num();
    OutMessages.Append(E->Inbox);
    E->Inbox.Reset();
    return N;
}

int32 USensorFusionCommsSubsystem::GetInboxSize(const FString& EndpointName) const
{
    const FEndpoint* E = FindEndpoint(EndpointName);
    return (E != nullptr) ? E->Inbox.Num() : 0;
}

void USensorFusionCommsSubsystem::DispatchFrame()
{
    if (Pending.Num() == 0)
        return;
    TArray<FCommsEnvelope> Batch;
    Batch = MoveTemp(Pending);
    Pending.Reset();

    for (const FCommsEnvelope& Env : Batch) {
        const bool bBroadcast = (Env.Receiver.IsEmpty() || Env.Receiver == TEXT("*"));
        if (bBroadcast) {
            for (FEndpoint& E : Endpoints) {
                if (E.Name == Env.Sender)
                    continue; // broadcast excludes the sender
                if (E.Inbox.Num() >= InboxCapacity) {
                    E.Inbox.RemoveAt(0);
                    ++Counters.Dropped;
                    WriteDropRecord(TEXT("inbox_full"), Env.MsgType, Env.Sender, E.Name, Env.TSim, Env.Frame);
                }
                E.Inbox.Add(Env);
                ++Counters.Received;
                WriteRecvRecord(Env, E.Name, true, false);
                GwForwardToExternal(Env, E.Name); // M3-R2: forward to the external endpoint's client
            }
        }
        else {
            FEndpoint* E = FindEndpoint(Env.Receiver);
            if (E == nullptr) {
                ++Counters.Dropped;
                WriteDropRecord(TEXT("unregistered_receiver"), Env.MsgType, Env.Sender, Env.Receiver, Env.TSim, Env.Frame);
                continue;
            }
            if (E->Inbox.Num() >= InboxCapacity) {
                E->Inbox.RemoveAt(0);
                ++Counters.Dropped;
                WriteDropRecord(TEXT("inbox_full"), Env.MsgType, Env.Sender, Env.Receiver, Env.TSim, Env.Frame);
            }
            E->Inbox.Add(Env);
            ++Counters.Received;
            WriteRecvRecord(Env, Env.Receiver, false, false);
            GwForwardToExternal(Env, Env.Receiver); // M3-R2: forward to the external endpoint's client
        }

        if (bLatched && (Env.MsgType == Comms_PoseShare || Env.MsgType == Comms_VehicleStatus)) {
            FLatchedValue& LV = Latched.FindOrAdd(MakeKey(Env.Sender, Env.MsgType));
            LV.Envelope = Env;
            LV.Valid = true;
        }
    }
}

// ---------------------------------------------------------------------------
// M3-R1 validation driver (settings "SensorFusion.Comms.SelfTest": true only)
// ---------------------------------------------------------------------------
void USensorFusionCommsSubsystem::SelfTestSend()
{
    const uint64 Delta = (CurrentFrame >= EnableFrame) ? (CurrentFrame - EnableFrame) : 0;
    const uint64 Base = (SelfTestDelayFrames > 0) ? (uint64)SelfTestDelayFrames : 0;

    if (SelfTestPhase == 0 && Delta >= Base) {
        SendMessage(TEXT("SimpleFlight"), TEXT(""), Comms_PoseShare, TEXT("{\"pos\":[10.0,20.0,-5.0],\"rot\":[0.0,0.0,90.0],\"domain\":\"air\"}"));
        SendMessage(TEXT("SimpleFlight"), TEXT("RovSimple"), Comms_TargetAssign, TEXT("{\"target_id\":\"T1\",\"pos\":[12.5,-30.0,-3.5],\"radius_m\":0.5,\"priority\":1,\"note\":\"self-test\"}"));
        SendMessage(TEXT("RovSimple"), TEXT(""), Comms_VehicleStatus, TEXT("{\"state\":\"ok\",\"task_id\":\"T1\",\"accepted\":true,\"eta_s\":5.0}"));
        SelfTestPhase = 1;
    }
    else if (SelfTestPhase == 2 && Delta >= Base + 30) {
        SelfTestBase = Counters;
        SendMessage(TEXT("SimpleFlight"), TEXT("RovSimple"), 999, TEXT("{}")); // unknown type
        SendMessage(TEXT("SimpleFlight"), TEXT("no_such_vehicle"), Comms_TargetAssign, TEXT("{}")); // unregistered receiver
        SendMessage(TEXT("SimpleFlight"), TEXT("RovSimple"), Comms_TargetAssign, TEXT("{bad json")); // invalid payload
        SelfTestPhase = 3;
    }
    else if (SelfTestPhase == 4 && Delta >= Base + 60) {
        SelfTestBase = Counters;
        // late endpoint: last-value cache should deliver POSE_SHARE + VEHICLE_STATUS
        RegisterEndpoint(TEXT("late_observer"), Comms_Ground);
        if (SelfTestBurst > 0) {
            for (int32 i = 0; i < SelfTestBurst; ++i) {
                SendMessage(TEXT("SimpleFlight"), TEXT("RovSimple"), Comms_TargetAssign, TEXT("{\"target_id\":\"burst\",\"pos\":[0,0,0],\"radius_m\":0.5,\"priority\":1}"));
            }
        }
        SelfTestPhase = 5;
    }
}

void USensorFusionCommsSubsystem::SelfTestVerify()
{
    if (SelfTestPhase == 1) {
        const FEndpoint* Rov = FindEndpoint(TEXT("RovSimple"));
        const FEndpoint* Drone = FindEndpoint(TEXT("SimpleFlight"));
        bool bPose = false, bTarget = false, bStatus = false;
        double TargetTSim = 0.0;
        uint64 TargetFrame = 0;
        if (Rov != nullptr) {
            for (const FCommsEnvelope& M : Rov->Inbox) {
                if (M.MsgType == Comms_PoseShare)
                    bPose = true;
                if (M.MsgType == Comms_TargetAssign) {
                    bTarget = true;
                    TargetTSim = M.TSim;
                    TargetFrame = M.Frame;
                }
            }
        }
        if (Drone != nullptr) {
            for (const FCommsEnvelope& M : Drone->Inbox) {
                if (M.MsgType == Comms_VehicleStatus)
                    bStatus = true;
            }
        }
        const bool bSameFrame = (TargetTSim == CurrentTSim) && (TargetFrame == CurrentFrame);
        const bool bPass = bPose && bTarget && bStatus && bSameFrame;
        UE_LOG(LogTemp, Log, TEXT("SensorFusionComms: SELFTEST phase1 %s pose=%d target=%d status=%d same_frame=%d target_t_sim=%.6f target_frame=%llu cur_t_sim=%.6f cur_frame=%llu"), bPass ? TEXT("PASS") : TEXT("FAIL"), bPose ? 1 : 0, bTarget ? 1 : 0, bStatus ? 1 : 0, bSameFrame ? 1 : 0, TargetTSim, (unsigned long long)TargetFrame, CurrentTSim, (unsigned long long)CurrentFrame);
        SelfTestPhase = 2;
    }
    else if (SelfTestPhase == 3) {
        const int64 dInvalid = Counters.Invalid - SelfTestBase.Invalid;
        const int64 dDropped = Counters.Dropped - SelfTestBase.Dropped;
        const bool bPass = (dInvalid == 2) && (dDropped == 1);
        UE_LOG(LogTemp, Log, TEXT("SensorFusionComms: SELFTEST phase2 %s invalid_delta=%lld dropped_delta=%lld"), bPass ? TEXT("PASS") : TEXT("FAIL"), (long long)dInvalid, (long long)dDropped);
        SelfTestPhase = 4;
    }
    else if (SelfTestPhase == 5) {
        const int64 dDropped = Counters.Dropped - SelfTestBase.Dropped;
        const FEndpoint* Late = FindEndpoint(TEXT("late_observer"));
        const int32 LateInbox = (Late != nullptr) ? Late->Inbox.Num() : -1;
        const bool bLatchedPass = (!bLatched) || (LateInbox == 2);
        const bool bPass = bLatchedPass && ((SelfTestBurst <= 0) || (dDropped >= (int64)SelfTestBurst - MaxQueue));
        UE_LOG(LogTemp, Log, TEXT("SensorFusionComms: SELFTEST phase3 %s burst=%d maxQueue=%d dropped_delta=%lld late_inbox=%d latched=%d"), bPass ? TEXT("PASS") : TEXT("FAIL"), SelfTestBurst, MaxQueue, (long long)dDropped, LateInbox, bLatched ? 1 : 0);
        SelfTestPhase = 6;
        LogCounters(TEXT("SELFTEST DONE"));
    }
}

// ---------------------------------------------------------------------------
// JSONL records: kind:"comms" discriminator (prep for M3-R2 merge into 5560)
// ---------------------------------------------------------------------------
void USensorFusionCommsSubsystem::WriteJsonLine(const FString& Line)
{
    if (CommsLogFile == nullptr)
        return;
    // Keep the conversion object alive while Serialize uses its buffer
    // (TCHAR_TO_UTF8 alone returns a pointer into a temporary).
    FTCHARToUTF8 Utf8(*Line);
    CommsLogFile->Serialize((void*)Utf8.Get(), (int64)Utf8.Length());
    // comms records are low-rate: flush so the log is readable even if the process
    // is terminated without a clean Deinitialize (validation / crash safety).
    CommsLogFile->Flush();
}

void USensorFusionCommsSubsystem::WriteSendRecord(const FCommsEnvelope& Env)
{
    const FString Line = FString::Printf(
        TEXT("{\"kind\":\"comms\",\"event\":\"send\",\"msg_type\":%d,\"sender\":\"%s\",\"receiver\":\"%s\","
             "\"t_sim\":%.6f,\"frame\":%llu,\"seq\":%u,\"t_wall\":%.6f,\"reply_to\":%u,\"ver\":%d,\"payload\":%s}"),
        Env.MsgType,
        *CommsEscapeJson(Env.Sender),
        *CommsEscapeJson(Env.Receiver),
        Env.TSim,
        (unsigned long long)Env.Frame,
        Env.Seq,
        Env.TWall,
        Env.ReplyTo,
        Env.Ver,
        *Env.Payload);
    WriteJsonLine(Line + TEXT("\n"));
    // M3-R2: the same record also goes to the 5560 unified stream (kind:"comms")
    PublishCommsLineToUnified(Line);
}

void USensorFusionCommsSubsystem::WriteRecvRecord(const FCommsEnvelope& Env, const FString& ReceiverName, bool bBroadcast, bool bLatchedFlag)
{
    const FString Line = FString::Printf(
        TEXT("{\"kind\":\"comms\",\"event\":\"recv\",\"msg_type\":%d,\"sender\":\"%s\",\"receiver\":\"%s\","
             "\"t_sim\":%.6f,\"frame\":%llu,\"seq\":%u,"
             "\"t_recv_sim\":%.6f,\"recv_frame\":%llu,\"broadcast\":%s,\"latched\":%s,\"payload\":%s}\n"),
        Env.MsgType,
        *CommsEscapeJson(Env.Sender),
        *CommsEscapeJson(ReceiverName),
        Env.TSim,
        (unsigned long long)Env.Frame,
        Env.Seq,
        CurrentTSim,
        (unsigned long long)CurrentFrame,
        bBroadcast ? TEXT("true") : TEXT("false"),
        bLatchedFlag ? TEXT("true") : TEXT("false"),
        *Env.Payload); // M3-R3: include payload so the receiver-side copy can be compared (G3)
    WriteJsonLine(Line);
}

void USensorFusionCommsSubsystem::WriteDropRecord(const FString& Reason, int32 MsgType, const FString& Sender, const FString& Receiver, double TSim, uint64 Frame)
{
    const FString Line = FString::Printf(
        TEXT("{\"kind\":\"comms\",\"event\":\"drop\",\"reason\":\"%s\",\"msg_type\":%d,\"sender\":\"%s\",\"receiver\":\"%s\","
             "\"t_sim\":%.6f,\"frame\":%llu}\n"),
        *Reason,
        MsgType,
        *CommsEscapeJson(Sender),
        *CommsEscapeJson(Receiver),
        TSim,
        (unsigned long long)Frame);
    WriteJsonLine(Line);
}

void USensorFusionCommsSubsystem::WriteInvalidRecord(const FString& Reason, int32 MsgType, const FString& Sender, const FString& Receiver)
{
    const FString Line = FString::Printf(
        TEXT("{\"kind\":\"comms\",\"event\":\"invalid\",\"reason\":\"%s\",\"msg_type\":%d,\"sender\":\"%s\",\"receiver\":\"%s\"}\n"),
        *Reason,
        MsgType,
        *CommsEscapeJson(Sender),
        *CommsEscapeJson(Receiver));
    WriteJsonLine(Line);
}

void USensorFusionCommsSubsystem::LogCounters(const FString& Tag)
{
    UE_LOG(LogTemp, Log, TEXT("SensorFusionComms: %s: sent=%lld received=%lld dropped=%lld invalid=%lld gateway_rx=%lld gateway_invalid=%lld gateway_dropped=%lld gateway_replied=%lld gateway_snapshot=%lld unified_published=%lld unified_late=%lld"), *Tag, (long long)Counters.Sent, (long long)Counters.Received, (long long)Counters.Dropped, (long long)Counters.Invalid, (long long)Counters.GatewayReceived, (long long)Counters.GatewayInvalid, (long long)Counters.GatewayDropped, (long long)Counters.GatewayReplied, (long long)Counters.GatewaySnapshot, (long long)Counters.UnifiedPublished, (long long)Counters.UnifiedLateSnapshot);
}

// ---------------------------------------------------------------------------
// M3-R2: 5560 unified stream (kind:"comms") + late-subscriber last-value
// ---------------------------------------------------------------------------
void USensorFusionCommsSubsystem::PublishCommsLineToUnified(const FString& Line)
{
    USensorFusionSubsystem* SF = (GetWorld() != nullptr) ? GetWorld()->GetSubsystem<USensorFusionSubsystem>() : nullptr;
    if (SF == nullptr)
        return;
    FTCHARToUTF8 Utf8(*Line);
    if (SF->PublishUnifiedRecord(Utf8.Get(), Utf8.Length()))
        ++Counters.UnifiedPublished;
}

void USensorFusionCommsSubsystem::CheckUnifiedSubscribers()
{
    USensorFusionSubsystem* SF = (GetWorld() != nullptr) ? GetWorld()->GetSubsystem<USensorFusionSubsystem>() : nullptr;
    if (SF == nullptr)
        return;
    const int32 NewSubs = SF->ConsumeNewZmqSubscribers();
    if (NewSubs <= 0)
        return;
    int32 Published = 0;
    for (const auto& KV : Latched) {
        if (!KV.Value.Valid)
            continue;
        const FCommsEnvelope& Env = KV.Value.Envelope;
        const FString Line = FString::Printf(
            TEXT("{\"kind\":\"comms\",\"event\":\"latched\",\"msg_type\":%d,\"sender\":\"%s\",\"receiver\":\"%s\","
                 "\"t_sim\":%.6f,\"frame\":%llu,\"seq\":%u,\"payload\":%s,\"replay_t_sim\":%.6f,\"replay_frame\":%llu}"),
            Env.MsgType,
            *CommsEscapeJson(Env.Sender),
            *CommsEscapeJson(Env.Receiver),
            Env.TSim,
            (unsigned long long)Env.Frame,
            Env.Seq,
            *Env.Payload,
            CurrentTSim,
            (unsigned long long)CurrentFrame);
        PublishCommsLineToUnified(Line);
        ++Counters.UnifiedLateSnapshot;
        ++Published;
    }
    UE_LOG(LogTemp, Log, TEXT("SensorFusionComms: 5560 late subscriber(s)=%d -> %d latched record(s) published (replay_frame=%llu)"), NewSubs, Published, (unsigned long long)CurrentFrame);
}

// ---------------------------------------------------------------------------
// M3-R2: 5561 gateway (ZMQ ROUTER; external DEALER clients)
// ---------------------------------------------------------------------------
void USensorFusionCommsSubsystem::InitGateway()
{
    if (GwSock != nullptr)
        return;
    GwCtx = zmq_ctx_new();
    if (GwCtx == nullptr) {
        UE_LOG(LogTemp, Warning, TEXT("SensorFusionComms: gateway context failed (errno=%d); gateway disabled, sim continues"), zmq_errno());
        return;
    }
    GwSock = zmq_socket(GwCtx, ZMQ_ROUTER);
    if (GwSock == nullptr) {
        UE_LOG(LogTemp, Warning, TEXT("SensorFusionComms: gateway ROUTER socket failed (errno=%d); gateway disabled, sim continues"), zmq_errno());
        zmq_ctx_term(GwCtx);
        GwCtx = nullptr;
        return;
    }
    int Linger = 0;
    zmq_setsockopt(GwSock, ZMQ_LINGER, &Linger, sizeof(Linger));
    const FString Endpoint = FString::Printf(TEXT("tcp://*:%d"), GatewayPort);
    if (zmq_bind(GwSock, TCHAR_TO_UTF8(*Endpoint)) != 0) {
        UE_LOG(LogTemp, Warning, TEXT("SensorFusionComms: gateway bind %s failed (errno=%d); gateway disabled, sim continues"), *Endpoint, zmq_errno());
        zmq_close(GwSock);
        GwSock = nullptr;
        zmq_ctx_term(GwCtx);
        GwCtx = nullptr;
        bGatewayActive = false;
        return;
    }
    bGatewayActive = true;
    UE_LOG(LogTemp, Log, TEXT("SensorFusionComms: gateway ROUTER bound to %s (non-blocking; external DEALER clients)"), *Endpoint);
    if (bGatewayAllowAnySender)
        UE_LOG(LogTemp, Log, TEXT("SensorFusionComms: gateway allowAnySender=1 (registered vehicle endpoints may be used as sender)"));
}

void USensorFusionCommsSubsystem::ShutdownGateway()
{
    if (GwSock != nullptr) {
        zmq_close(GwSock);
        GwSock = nullptr;
    }
    if (GwCtx != nullptr) {
        zmq_ctx_term(GwCtx);
        GwCtx = nullptr;
    }
    bGatewayActive = false;
}

void USensorFusionCommsSubsystem::PollGateway()
{
    if (!bGatewayActive || GwSock == nullptr)
        return;
    for (;;) {
        zmq_msg_t IdMsg;
        zmq_msg_init(&IdMsg);
        const int nId = zmq_msg_recv(&IdMsg, GwSock, ZMQ_DONTWAIT);
        if (nId < 0) {
            zmq_msg_close(&IdMsg);
            break;
        }
        TArray<uint8> Identity;
        const int32 IdSize = (int32)zmq_msg_size(&IdMsg);
        if (IdSize > 0)
            Identity.Append((const uint8*)zmq_msg_data(&IdMsg), IdSize);
        const bool bMore = zmq_msg_more(&IdMsg) != 0;
        zmq_msg_close(&IdMsg);
        if (!bMore)
            continue;

        zmq_msg_t PayMsg;
        zmq_msg_init(&PayMsg);
        const int nPay = zmq_msg_recv(&PayMsg, GwSock, ZMQ_DONTWAIT);
        FString Payload;
        bool bMoreFrames = false;
        if (nPay >= 0) {
            const int32 PaySize = (int32)zmq_msg_size(&PayMsg);
            if (PaySize > 0) {
                TArray<uint8> Buf;
                Buf.Append((const uint8*)zmq_msg_data(&PayMsg), PaySize);
                Buf.Add(0);
                Payload = FString(UTF8_TO_TCHAR((const char*)Buf.GetData()));
            }
            bMoreFrames = zmq_msg_more(&PayMsg) != 0;
        }
        zmq_msg_close(&PayMsg);
        while (bMoreFrames) {
            zmq_msg_t Extra;
            zmq_msg_init(&Extra);
            if (zmq_msg_recv(&Extra, GwSock, ZMQ_DONTWAIT) < 0) {
                zmq_msg_close(&Extra);
                break;
            }
            bMoreFrames = zmq_msg_more(&Extra) != 0;
            zmq_msg_close(&Extra);
        }
        GwHandleInbound(Identity, Payload);
    }
}

USensorFusionCommsSubsystem::FGwClient* USensorFusionCommsSubsystem::FindGwClient(const TArray<uint8>& Identity)
{
    const FString Key = GwIdentityKey(Identity);
    for (FGwClient& C : GwClients) {
        if (C.Key == Key)
            return &C;
    }
    return nullptr;
}

FString USensorFusionCommsSubsystem::GwIdentityKey(const TArray<uint8>& Identity)
{
    static const TCHAR* Hex = TEXT("0123456789abcdef");
    FString Key;
    Key.Reserve(Identity.Num() * 2);
    for (const uint8 B : Identity) {
        Key.AppendChar(Hex[(B >> 4) & 0xF]);
        Key.AppendChar(Hex[B & 0xF]);
    }
    return Key;
}

void USensorFusionCommsSubsystem::GwQueueReply(const TArray<uint8>& Identity, const FString& Json)
{
    FGwPendingReply R;
    R.Identity = Identity;
    R.Json = Json;
    GwPendingReplies.Add(R);
}

void USensorFusionCommsSubsystem::GwFlushReplies()
{
    if (!bGatewayActive || GwSock == nullptr) {
        GwPendingReplies.Reset();
        return;
    }
    for (const FGwPendingReply& R : GwPendingReplies) {
        const int rc = zmq_send(GwSock, R.Identity.GetData(), (size_t)R.Identity.Num(), ZMQ_SNDMORE | ZMQ_DONTWAIT);
        if (rc < 0) {
            ++Counters.GatewayDropped;
            continue;
        }
        FTCHARToUTF8 Utf8(*R.Json);
        const int rc2 = zmq_send(GwSock, Utf8.Get(), (size_t)Utf8.Length(), ZMQ_DONTWAIT);
        if (rc2 < 0)
            ++Counters.GatewayDropped;
        else
            ++Counters.GatewayReplied;
    }
    GwPendingReplies.Reset();
}

void USensorFusionCommsSubsystem::GwSendSnapshot(const TArray<uint8>& Identity)
{
    int32 Count = 0;
    for (const auto& KV : Latched) {
        if (!KV.Value.Valid)
            continue;
        const FCommsEnvelope& Env = KV.Value.Envelope;
        const FString Json = FString::Printf(
            TEXT("{\"op\":\"latched\",\"msg_type\":%d,\"sender\":\"%s\",\"receiver\":\"%s\",\"t_sim\":%.6f,\"frame\":%llu,\"seq\":%u,\"payload\":%s,\"replay_t_sim\":%.6f,\"replay_frame\":%llu}"),
            Env.MsgType,
            *CommsEscapeJson(Env.Sender),
            *CommsEscapeJson(Env.Receiver),
            Env.TSim,
            (unsigned long long)Env.Frame,
            Env.Seq,
            *Env.Payload,
            CurrentTSim,
            (unsigned long long)CurrentFrame);
        GwQueueReply(Identity, Json);
        ++Counters.GatewaySnapshot;
        ++Count;
    }
    UE_LOG(LogTemp, Log, TEXT("SensorFusionComms: gateway snapshot -> %d latched record(s) queued (replay_frame=%llu)"), Count, (unsigned long long)CurrentFrame);
}

void USensorFusionCommsSubsystem::GwForwardToExternal(const FCommsEnvelope& Env, const FString& EndpointName)
{
    if (!bGatewayActive)
        return;
    const TArray<uint8>* Id = GwSenderIdentity.Find(EndpointName);
    if (Id == nullptr)
        return;
    const FString Json = FString::Printf(
        TEXT("{\"op\":\"msg\",\"msg_type\":%d,\"sender\":\"%s\",\"receiver\":\"%s\",\"t_sim\":%.6f,\"frame\":%llu,\"seq\":%u,\"payload\":%s}"),
        Env.MsgType,
        *CommsEscapeJson(Env.Sender),
        *CommsEscapeJson(EndpointName),
        Env.TSim,
        (unsigned long long)Env.Frame,
        Env.Seq,
        *Env.Payload);
    GwQueueReply(*Id, Json);
}

void USensorFusionCommsSubsystem::GwHandleInbound(const TArray<uint8>& Identity, const FString& Payload)
{
    ++Counters.GatewayReceived;

    const bool bNewClient = (FindGwClient(Identity) == nullptr);
    if (bNewClient) {
        FGwClient C;
        C.Identity = Identity;
        C.Key = GwIdentityKey(Identity);
        GwClients.Add(C);
    }

    TSharedPtr<FJsonObject> Obj;
    TSharedRef<TJsonReader<>> Reader = TJsonReaderFactory<>::Create(Payload);
    if (Payload.IsEmpty() || !FJsonSerializer::Deserialize(Reader, Obj) || !Obj.IsValid()) {
        ++Counters.GatewayInvalid;
        UE_LOG(LogTemp, Warning, TEXT("SensorFusionComms: gateway bad JSON (%d chars) dropped"), Payload.Len());
        GwQueueReply(Identity, TEXT("{\"op\":\"error\",\"reason\":\"bad_json\"}"));
        return;
    }

    FString Op = TEXT("send");
    Obj->TryGetStringField(TEXT("op"), Op);

    // 门户新连接（首包）→ 立即回 last-value 快照
    if (bNewClient)
        GwSendSnapshot(Identity);

    if (Op == TEXT("snapshot")) {
        GwSendSnapshot(Identity);
        return;
    }
    if (Op == TEXT("ping")) {
        GwQueueReply(Identity, TEXT("{\"op\":\"pong\"}"));
        return;
    }
    if (Op == TEXT("register")) {
        FString Sender;
        Obj->TryGetStringField(TEXT("sender"), Sender);
        if (Sender.IsEmpty()) {
            ++Counters.GatewayInvalid;
            GwQueueReply(Identity, TEXT("{\"op\":\"error\",\"reason\":\"missing_sender\"}"));
            return;
        }
        if (FindEndpoint(Sender) == nullptr) {
            if (!RegisterEndpoint(Sender, Comms_External)) {
                ++Counters.GatewayInvalid;
                GwQueueReply(Identity, TEXT("{\"op\":\"error\",\"reason\":\"register_failed\"}"));
                return;
            }
        }
        GwSenderIdentity.Add(Sender, Identity);
        GwQueueReply(Identity, FString::Printf(TEXT("{\"op\":\"ack\",\"status\":\"registered\",\"sender\":\"%s\"}"), *CommsEscapeJson(Sender)));
        return;
    }
    if (Op != TEXT("send")) {
        ++Counters.GatewayInvalid;
        GwQueueReply(Identity, FString::Printf(TEXT("{\"op\":\"error\",\"reason\":\"unknown_op\",\"op\":\"%s\"}"), *CommsEscapeJson(Op)));
        return;
    }

    // ---- op == "send" ----
    double MsgTypeD = 0.0;
    if (!Obj->TryGetNumberField(TEXT("msg_type"), MsgTypeD)) {
        ++Counters.GatewayInvalid;
        GwQueueReply(Identity, TEXT("{\"op\":\"error\",\"reason\":\"missing_msg_type\"}"));
        return;
    }
    const int32 MsgType = (int32)MsgTypeD;
    if (!IsValidMessageType(MsgType)) {
        ++Counters.GatewayInvalid;
        WriteInvalidRecord(TEXT("gateway_unknown_type"), MsgType, TEXT("gateway"), TEXT(""));
        UE_LOG(LogTemp, Warning, TEXT("SensorFusionComms: gateway rejected unknown msg_type %d"), MsgType);
        GwQueueReply(Identity, FString::Printf(TEXT("{\"op\":\"error\",\"reason\":\"unknown_type\",\"msg_type\":%d}"), MsgType));
        return;
    }

    FString Sender;
    Obj->TryGetStringField(TEXT("sender"), Sender);
    if (Sender.IsEmpty()) {
        ++Counters.GatewayInvalid;
        GwQueueReply(Identity, TEXT("{\"op\":\"error\",\"reason\":\"missing_sender\"}"));
        return;
    }
    FString Receiver;
    Obj->TryGetStringField(TEXT("receiver"), Receiver);

    const TSharedPtr<FJsonObject>* PayloadObj = nullptr;
    if (!Obj->TryGetObjectField(TEXT("payload"), PayloadObj) || PayloadObj == nullptr || !PayloadObj->IsValid()) {
        ++Counters.GatewayInvalid;
        GwQueueReply(Identity, TEXT("{\"op\":\"error\",\"reason\":\"invalid_payload\"}"));
        return;
    }
    FString PayloadText;
    {
        // condensed (single-line) writer: the payload text is embedded in one JSONL line
        TSharedRef<TJsonWriter<TCHAR, TCondensedJsonPrintPolicy<TCHAR>>> Writer =
            TJsonWriterFactory<TCHAR, TCondensedJsonPrintPolicy<TCHAR>>::Create(&PayloadText);
        FJsonSerializer::Serialize(PayloadObj->ToSharedRef(), Writer);
    }
    if (PayloadText.Len() > GatewayMaxPayload) {
        ++Counters.GatewayInvalid;
        UE_LOG(LogTemp, Warning, TEXT("SensorFusionComms: gateway payload too large (%d chars > %d) dropped"), PayloadText.Len(), GatewayMaxPayload);
        GwQueueReply(Identity, FString::Printf(TEXT("{\"op\":\"error\",\"reason\":\"payload_too_large\",\"limit\":%d}"), GatewayMaxPayload));
        return;
    }

    // sender: external endpoint (auto-register on first use, domain = Comms_External);
    // M3-R3: GatewayAllowAnySender=true also allows an already-registered vehicle
    // endpoint (e.g. ROV / drone) as sender — the demo script acts for the vehicle.
    FEndpoint* SenderEp = FindEndpoint(Sender);
    if (SenderEp == nullptr) {
        RegisterEndpoint(Sender, Comms_External);
        SenderEp = FindEndpoint(Sender);
    }
    if (SenderEp == nullptr || (SenderEp->Domain != Comms_External && !bGatewayAllowAnySender)) {
        ++Counters.GatewayDropped;
        GwQueueReply(Identity, FString::Printf(TEXT("{\"op\":\"error\",\"reason\":\"sender_not_external\",\"sender\":\"%s\"}"), *CommsEscapeJson(Sender)));
        return;
    }
    if (SenderEp->Domain == Comms_External)
        GwSenderIdentity.Add(Sender, Identity); // forward bus messages addressed to external endpoints

    const bool bBroadcast = Receiver.IsEmpty() || Receiver == TEXT("*");
    if (!bBroadcast && FindEndpoint(Receiver) == nullptr) {
        ++Counters.GatewayDropped;
        WriteDropRecord(TEXT("gateway_unknown_receiver"), MsgType, Sender, Receiver, CurrentTSim, CurrentFrame);
        UE_LOG(LogTemp, Warning, TEXT("SensorFusionComms: gateway unknown receiver '%s' dropped"), *Receiver);
        GwQueueReply(Identity, FString::Printf(TEXT("{\"op\":\"error\",\"reason\":\"unknown_receiver\",\"receiver\":\"%s\"}"), *CommsEscapeJson(Receiver)));
        return;
    }

    LastSendReject.Reset();
    const uint32 Seq = SendMessage(Sender, Receiver, MsgType, PayloadText);
    if (Seq == 0) {
        ++Counters.GatewayDropped;
        const FString Reason = LastSendReject.IsEmpty() ? FString(TEXT("rejected")) : LastSendReject;
        GwQueueReply(Identity, FString::Printf(TEXT("{\"op\":\"error\",\"reason\":\"%s\"}"), *CommsEscapeJson(Reason)));
        return;
    }
    GwQueueReply(Identity, FString::Printf(TEXT("{\"op\":\"ack\",\"status\":\"accepted\",\"seq\":%u,\"msg_type\":%d,\"sender\":\"%s\",\"receiver\":\"%s\",\"t_sim\":%.6f,\"frame\":%llu}"), Seq, MsgType, *CommsEscapeJson(Sender), *CommsEscapeJson(Receiver), CurrentTSim, (unsigned long long)CurrentFrame));
}
