// SensorFusionWaterPressure.h — Round 4 (U5 "socket" validation sensor)
//
// New sensor: water pressure derived from the MuJoCo ROV ground-truth depth.
//   P = P_atm + rho * g * h
//   h = WaterSurfaceZ - z_mujoco   (metres below the water surface)
//   P_atm = 101325 Pa, rho = 1025 kg/m^3 (seawater), g = 9.80665 m/s^2
//
// Attached only through USensorFusionSubsystem::RegisterSensorInstance() with
// the reserved enum value Sensor_Reserved_WaterPressure (201). This file + one
// registration call is all that is needed for a new sensor: no change to the
// outlet (JSONL / ZMQ) or the four-domain collector framework.
#pragma once

#include "CoreMinimal.h"
#include "SensorFusionSubsystem.h"
#include "MuJoCo/Core/AMjManager.h"
#include "MuJoCo/Core/MjPhysicsEngine.h"

class FSensorFusionWaterPressureSensor : public ISensorFusionSensor
{
public:
    // Water surface height (MuJoCo metres, +up). Bridge default WaterSurfaceZ = -2.0
    // (map sea surface Z = -200 cm, see URovMuJoCoBridge::WaterSurfaceZ).
    explicit FSensorFusionWaterPressureSensor(float InWaterSurfaceZ = -2.0f)
        : WaterSurfaceZ(InWaterSurfaceZ)
    {
    }

    virtual bool Sample(USensorFusionSubsystem::FUnifiedSample& Out) override
    {
        AAMjManager* Mgr = AAMjManager::GetManager();
        if (Mgr == nullptr || Mgr->PhysicsEngine == nullptr)
            return false;
        mjModel* Model = Mgr->PhysicsEngine->GetModel();
        mjData* Data = Mgr->PhysicsEngine->GetData();
        if (Model == nullptr || Data == nullptr)
            return false;

        // Resolve the ROV body by name suffix "rov" (same convention as the bridge).
        if (RovBodyId < 0 || RovBodyId >= Model->nbody)
        {
            RovBodyId = 0;
            if (Model->names != nullptr && Model->name_bodyadr != nullptr)
            {
                for (int32 i = 0; i < Model->nbody; ++i)
                {
                    const char* Name = Model->names + Model->name_bodyadr[i];
                    if (Name != nullptr &&
                        FString(UTF8_TO_TCHAR(Name)).EndsWith(TEXT("rov"), ESearchCase::IgnoreCase))
                    {
                        RovBodyId = i;
                        break;
                    }
                }
            }
        }
        const int32 B = (RovBodyId >= 0 && RovBodyId < Model->nbody) ? RovBodyId : 0;

        const double Z = (double)Data->xpos[3 * B + 2];            // MuJoCo z (m, +up)
        const double Depth = (double)WaterSurfaceZ - Z;            // m below water surface
        // Hydrostatic pressure (seawater): P = P_atm + rho * g * h
        const double Pressure = 101325.0 + 1025.0 * 9.80665 * Depth; // Pa

        Out.SourceTime = (double)Data->time;
        Out.PosX = (float)Data->xpos[3 * B + 0];   // MuJoCo metres (context)
        Out.PosY = (float)Data->xpos[3 * B + 1];
        Out.PosZ = (float)Z;
        Out.Value = (float)Pressure;               // Pa
        Out.Extra[0] = (float)Depth;               // m below surface
        Out.Extra[1] = (float)Z;                   // MuJoCo z (m)
        Out.Extra[2] = WaterSurfaceZ;              // surface z (m)
        Out.ExtraCount = 3;
        Out.Valid = true;
        return true;
    }

private:
    float WaterSurfaceZ = -2.0f;
    int32 RovBodyId = -1;
};
