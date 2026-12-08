/**
 * @file gear_train_sim.h
 * @brief Mechanical plant for the PC simulation: one input-shaft position
 *        drives all four MT6701 wheels through the gear train.
 *
 * Header-only so the chip simulator, the integration harness and the
 * standalone decoder test share one model of the hardware.  The model is
 * written from the mechanics, not from the decoder: a driven wheel meshes
 * with the sun, so it turns InputTeeth/teeth revolutions per input
 * revolution in the opposite sense, and its chip reports that wheel's
 * absolute angle.
 */
#ifndef SIM_GEAR_TRAIN_SIM_H
#define SIM_GEAR_TRAIN_SIM_H

#include <cstddef>
#include <cstdint>

#include "gear_config.h" /* EncoderRole, GearAngles, GearConfig */
#include "mt6701.h"      /* Mt6701::CountsPerTurn */

namespace GearTrainSim
{
/** MT6701 counts per wheel revolution. */
constexpr uint32_t CountsPerTurn = Mt6701::CountsPerTurn;

/** One full cycle of the sensor readings: TurnRange input turns, the LCM of
 *  the driven tooth counts.  Wrapping here keeps the model's integer
 *  arithmetic in range and matches the hardware's aliasing. */
constexpr uint32_t ShaftRange = GearConfig::TurnRange * CountsPerTurn;

/** Input position wrapped into one sensor cycle, in 1/16384 turn counts. */
inline uint32_t WrapShaftPosition(uint32_t inputCounts)
{
    return inputCounts % ShaftRange;
}

/** Sun wheel angle: the Sun chip is 1:1 with the input shaft. */
inline uint16_t SunAngle(uint32_t inputCounts)
{
    return static_cast<uint16_t>(inputCounts % CountsPerTurn);
}

/** Driven wheel angle in counts.  The wheel turns InputTeeth/teeth
 *  revolutions per input revolution in the opposite sense, so its
 *  fractional revolution is frac(-inputCounts * InputTeeth / (teeth *
 *  16384)).  inputCounts must be < ShaftRange (wrap it first). */
inline uint16_t WheelAngle(uint32_t inputCounts, uint16_t teeth)
{
    const uint32_t countsPerCycle = teeth * CountsPerTurn;
    const uint32_t forwardPhase =
        (GearConfig::InputTeeth * inputCounts) % countsPerCycle;
    const uint32_t wheelCounts =
        (countsPerCycle - forwardPhase) % countsPerCycle;
    const uint32_t angle = (wheelCounts + teeth / 2u) / teeth;
    return static_cast<uint16_t>(angle % CountsPerTurn); /* 16384 -> 0 */
}

/** All four wheel angles at one input position, indexed by EncoderRole.
 *  inputCounts is wrapped into one sensor cycle first. */
inline GearAngles AnglesAt(uint32_t inputCounts)
{
    inputCounts = WrapShaftPosition(inputCounts);

    GearAngles angles = {};
    angles[EncoderRole::Sun] = SunAngle(inputCounts);
    for (size_t i = 0u; i < GearConfig::DrivenCount; i++)
    {
        angles[GearConfig::DrivenRole(i)] =
            WheelAngle(inputCounts, GearConfig::DrivenTeethCounts[i]);
    }
    return angles;
}
} // namespace GearTrainSim

#endif /* SIM_GEAR_TRAIN_SIM_H */
