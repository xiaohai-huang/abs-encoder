/**
 * @file sim_control.h
 * @brief Shared fault-injection state and helpers for the PC tools.
 *
 * The console and the web GUI expose the same fault vocabulary; both drive
 * the fake chips through these helpers so the two front ends cannot drift.
 */
#ifndef SIM_COMMON_SIM_CONTROL_H
#define SIM_COMMON_SIM_CONTROL_H

#include <cstdint>
#include <cstring>

#include "gear_config.h"      /* EncoderRole, RoleArray */
#include "mt6701.h"           /* Mt6701::StatusFieldMask */
#include "mt6701_slave_sim.h" /* Mt6701SlaveSim */

namespace SimControl
{
/** Fault-injection state per encoder role, mirrored into the fake chips. */
struct FaultState
{
    bool    Track;
    bool    Crc;
    bool    Stuck;
    uint8_t Field;
};

/** Clear every injected fault and reset the state. */
inline void ClearFaults(RoleArray<FaultState>& faults)
{
    const uint8_t roleCount = static_cast<uint8_t>(EncoderRole::RoleCount);
    for (uint8_t index = 0u; index < roleCount; index++)
    {
        const EncoderRole role = static_cast<EncoderRole>(index);
        faults[role] = FaultState();
        Mt6701SlaveSim::SetTrackLoss(role, false);
        Mt6701SlaveSim::SetCrcBroken(role, false);
        Mt6701SlaveSim::SetStuck(role, false);
        Mt6701SlaveSim::SetFieldStatus(role, 0u);
    }
}

/** Apply one fault setting.  For track/CRC/stuck, a zero value disables the
 *  fault; for "field" the value is the raw Mg status.  Returns false for an
 *  unknown kind. */
inline bool ApplyFault(RoleArray<FaultState>& faults, EncoderRole role,
                       const char* kind, long value)
{
    const bool enabled = value != 0;
    if (std::strcmp(kind, "track") == 0 ||
        std::strcmp(kind, "trackloss") == 0)
    {
        faults[role].Track = enabled;
        Mt6701SlaveSim::SetTrackLoss(role, enabled);
        return true;
    }
    if (std::strcmp(kind, "crc") == 0)
    {
        faults[role].Crc = enabled;
        Mt6701SlaveSim::SetCrcBroken(role, enabled);
        return true;
    }
    if (std::strcmp(kind, "stuck") == 0)
    {
        faults[role].Stuck = enabled;
        Mt6701SlaveSim::SetStuck(role, enabled);
        return true;
    }
    if (std::strcmp(kind, "field") == 0)
    {
        faults[role].Field = static_cast<uint8_t>(
            value & static_cast<long>(Mt6701::StatusFieldMask));
        Mt6701SlaveSim::SetFieldStatus(role, faults[role].Field);
        return true;
    }
    return false;
}
} // namespace SimControl

#endif /* SIM_COMMON_SIM_CONTROL_H */
