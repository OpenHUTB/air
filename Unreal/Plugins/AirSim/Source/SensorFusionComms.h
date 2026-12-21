// SensorFusionComms.h — Milestone 3: in-process vehicle-to-vehicle message bus
//   M3-R1: message model + in-process bus
//   M3-R2: 5561 gateway (ZMQ ROUTER/DEALER) + merge into the 5560 unified stream
//
// Design basis: E:\Projects\underwater\hutb_3788_milestone3_design_2026-12-18.md
//   §3.4 message model, §3.5 channel design, §3.6 semantics, §3.7 switch/isolation.
//
// USensorFusionCommsSubsystem (UWorldSubsystem) — all work happens in the
// OnWorldPostActorTick callback on the game thread; non-blocking sockets only.
//
// Settings (nested in the existing "SensorFusion" block):
//   "SensorFusion": {
//     "Comms": {
//       "Enabled": false,          // default false: no endpoints, no log, no port
//       "MaxQueue": 1024,          // pending send queue capacity per frame
//       "InboxCapacity": 1024,     // per-endpoint inbox capacity (oldest dropped when full)
//       "Latched": true,           // last-value cache for POSE_SHARE / VEHICLE_STATUS
//       "LogPath": "",             // default <Project>/Saved/Logs/SensorFusionComms_<UTC>.jsonl
//       "GatewayEnabled": false,   // M3-R2: 5561 ROUTER gateway (default false)
//       "GatewayPort": 5561,       // M3-R2: gateway port (default 5561)
//       "GatewayMaxPayload": 65536,// M3-R2: max payload bytes accepted via the gateway
//       "SelfTest": false,         // validation driver only (default off)
//       "SelfTestBurst": 0,        // queue-full isolation test burst size
//       "SelfTestDelayFrames": 30  // self-test start delay (frames after enable)
//     }
//   }
//
// Reads public getters of USensorFusionSubsystem (GetSimTime / GetGlobalFrame /
// IsEnabled) and, since M3-R2, its minimal wiring methods PublishUnifiedRecord /
// ConsumeNewZmqSubscribers (5560 unified outlet).
#pragma once

#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "SensorFusionComms.generated.h"

UCLASS()
class AIRSIM_API USensorFusionCommsSubsystem : public UWorldSubsystem
{
    GENERATED_BODY()

public:
    virtual void Initialize(FSubsystemCollectionBase& Collection) override;
    virtual void Deinitialize() override;

    // Message type ids: core 1-3; reserved extension 100-199; user-defined >= 1000.
    enum ECommsMessageType : int32
    {
        Comms_PoseShare = 1, // POSE_SHARE (broadcast, periodic)
        Comms_TargetAssign = 2, // TARGET_ASSIGN (unicast)
        Comms_VehicleStatus = 3, // VEHICLE_STATUS (broadcast heartbeat / ack)
        Comms_Reserved_First = 100,
        Comms_Reserved_Last = 199,
        Comms_User_First = 1000
    };

    // Endpoint domain (informational only)
    enum ECommsDomain : int32
    {
        Comms_Air = 0,
        Comms_Sea = 1,
        Comms_Ground = 2,
        Comms_External = 3 // M3-R2: endpoint that exists only via the 5561 gateway
    };

    // Message envelope (FCommsEnvelope): JSON record in the comms log.
    struct FCommsEnvelope
    {
        int32 MsgType = 0;
        FString Sender;
        FString Receiver; // "" or "*" = broadcast
        double TSim = 0.0; // unified clock T_sim at send (seconds)
        uint64 Frame = 0; // global frame at send
        uint32 Seq = 0; // per (sender,msg_type) sequence, starts at 1
        FString Payload; // JSON object text
        double TWall = 0.0; // sender wall epoch seconds
        uint32 ReplyTo = 0; // optional correlation (ACK) - reserved
        int32 Ver = 1; // schema version
    };

    struct FCommsCounters
    {
        int64 Sent = 0; // accepted into the pending queue
        int64 Received = 0; // delivered copies (per receiver endpoint)
        int64 Dropped = 0; // dropped: unknown receiver, queue full, inbox full
        int64 Invalid = 0; // rejected at Send: unknown type, invalid payload, unknown sender
        // M3-R2: 5561 gateway + 5560 unified stream
        int64 GatewayReceived = 0; // inbound frames received on the gateway
        int64 GatewayInvalid = 0; // gateway rejects: bad JSON/type/payload/size/op
        int64 GatewayDropped = 0; // gateway drops: unknown receiver / send rejected
        int64 GatewayReplied = 0; // gateway replies sent (acks/errors/snapshots/forwards)
        int64 GatewaySnapshot = 0; // latched snapshot records sent to gateway clients
        int64 UnifiedPublished = 0; // comms records published to the 5560 stream
        int64 UnifiedLateSnapshot = 0; // latched records published to 5560 for late subscribers
    };

    bool IsCommsEnabled() const { return bCommsEnabled; }
    bool IsGatewayActive() const { return bGatewayActive; }

    // Endpoint registry: a new vehicle endpoint only needs this one call.
    bool RegisterEndpoint(const FString& Name, int32 Domain);

    // Send a message (enqueued; dispatched at the end of the same frame).
    // Returns the assigned seq (>=1) on success, 0 when rejected (counters updated;
    // the reject reason is in LastSendReject).
    uint32 SendMessage(const FString& Sender, const FString& Receiver, int32 MsgType, const FString& PayloadJson);

    // Read/drain a receiver inbox (for in-process consumers).
    int32 DrainInbox(const FString& EndpointName, TArray<FCommsEnvelope>& OutMessages);
    int32 GetInboxSize(const FString& EndpointName) const;

    const FCommsCounters& GetCounters() const { return Counters; }

private:
    void OnWorldPostActorTick(UWorld* World, ELevelTick TickType, float DeltaSeconds);
    bool TryEnableFromSettings();
    void RegisterEndpointsFromSettings();
    void DispatchFrame();
    void SelfTestSend();
    void SelfTestVerify();

    struct FEndpoint
    {
        FString Name;
        int32 Domain = 0;
        TArray<FCommsEnvelope> Inbox;
    };

    struct FLatchedValue
    {
        FCommsEnvelope Envelope;
        bool Valid = false;
    };

    // ---- M3-R2: gateway (5561) state ----
    struct FGwPendingReply
    {
        TArray<uint8> Identity;
        FString Json;
    };

    struct FGwClient
    {
        TArray<uint8> Identity;
        FString Key; // hex identity
    };

    FEndpoint* FindEndpoint(const FString& Name);
    const FEndpoint* FindEndpoint(const FString& Name) const;
    static FString MakeKey(const FString& Sender, int32 MsgType);
    static bool IsValidMessageType(int32 MsgType);
    static bool IsValidJsonObject(const FString& Text);
    void WriteSendRecord(const FCommsEnvelope& Env);
    void WriteRecvRecord(const FCommsEnvelope& Env, const FString& ReceiverName, bool bBroadcast, bool bLatched);
    void WriteDropRecord(const FString& Reason, int32 MsgType, const FString& Sender, const FString& Receiver, double TSim, uint64 Frame);
    void WriteInvalidRecord(const FString& Reason, int32 MsgType, const FString& Sender, const FString& Receiver);
    void WriteJsonLine(const FString& Line);
    void LogCounters(const FString& Tag);

    // M3-R2: 5560 unified stream (kind:"comms" records) + late-subscriber snapshots
    void PublishCommsLineToUnified(const FString& Line);
    void CheckUnifiedSubscribers();

    // M3-R2: 5561 gateway
    void InitGateway();
    void ShutdownGateway();
    void PollGateway();
    void GwHandleInbound(const TArray<uint8>& Identity, const FString& Payload);
    void GwQueueReply(const TArray<uint8>& Identity, const FString& Json);
    void GwFlushReplies();
    void GwSendSnapshot(const TArray<uint8>& Identity);
    void GwForwardToExternal(const FCommsEnvelope& Env, const FString& EndpointName);
    FGwClient* FindGwClient(const TArray<uint8>& Identity);
    static FString GwIdentityKey(const TArray<uint8>& Identity);

private:
    bool bEnableAttempted = false;
    bool bCommsEnabled = false;
    int32 MaxQueue = 1024;
    int32 InboxCapacity = 1024;
    bool bLatched = true;
    bool bSelfTest = false;
    int32 SelfTestBurst = 0;
    int32 SelfTestDelayFrames = 30;
    FString CommsLogPath;
    FArchive* CommsLogFile = nullptr;
    FDelegateHandle PostActorTickHandle;

    TArray<FEndpoint> Endpoints;
    TArray<FCommsEnvelope> Pending;
    TMap<FString, FLatchedValue> Latched;
    TMap<FString, uint32> NextSeq;
    FCommsCounters Counters;
    FString LastSendReject; // M3-R2: reason of the last rejected SendMessage

    // M3-R2: gateway settings/state
    bool bGatewayEnabled = false;
    int32 GatewayPort = 5561;
    int32 GatewayMaxPayload = 65536;
    bool bGatewayAllowAnySender = false; // M3-R3: allow registered vehicle endpoints as gateway sender
    bool bGatewayActive = false;
    void* GwCtx = nullptr; // zmq_ctx_t*
    void* GwSock = nullptr; // zmq_socket (ZMQ_ROUTER)
    TArray<FGwClient> GwClients; // identities seen on the gateway
    TArray<FGwPendingReply> GwPendingReplies;
    TMap<FString, TArray<uint8>> GwSenderIdentity; // external endpoint name -> DEALER identity

    uint64 EnableFrame = 0;
    int32 SelfTestPhase = 0;
    FCommsCounters SelfTestBase;
    double CurrentTSim = 0.0;
    uint64 CurrentFrame = 0;
};
