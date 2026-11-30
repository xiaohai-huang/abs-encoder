/**
 * @file mt6701_slave_sim.cpp
 * @brief Simulated MT6701 SSI slaves.  The frame itself is built by the
 *        production protocol layer (Mt6701::EncodeFrame), so the SSI
 *        layout and CRC cannot drift between firmware and simulation.
 */
#include "mt6701_slave_sim.h"

#include <cstddef> /* size_t: explicit, not every libstdc++ leaks it via
                      <cstdint> */

#include "gear_train_sim.h"
#include "mt6701.h"

namespace
{
constexpr size_t ChipCount = static_cast<size_t>(EncoderRole::RoleCount);

size_t RoleIndex(EncoderRole encoder)
{
    return static_cast<size_t>(encoder);
}
} // namespace

Mt6701SlaveSim::SimulatedChip Mt6701SlaveSim::_chips[ChipCount];
uint32_t Mt6701SlaveSim::_shaftCounts = 0u;

void Mt6701SlaveSim::BuildFrame(SimulatedChip& chip)
{
    uint8_t status = 0u;
    if (chip.HasTrackLoss)
    {
        status |= Mt6701::StatusTrackLossMask;
    }
    status |= static_cast<uint8_t>(chip.FieldStatus & Mt6701::StatusFieldMask);

    chip.Frame = Mt6701::EncodeFrame(chip.Angle, status);
    if (chip.IsCrcBroken)
    {
        chip.Frame ^= 0x01u; /* corrupt the CRC field */
    }
}

void Mt6701SlaveSim::Init()
{
    for (size_t i = 0u; i < ChipCount; i++)
    {
        _chips[i].Angle = 0u;
        _chips[i].HasTrackLoss = false;
        _chips[i].IsCrcBroken = false;
        _chips[i].IsStuck = false;
        _chips[i].FieldStatus = 0u;
        _chips[i].Frame = 0u;
        _chips[i].ByteIndex = -1;
    }
    _shaftCounts = 0u;
}

void Mt6701SlaveSim::SetShaftPosition(uint32_t inputCounts)
{
    _shaftCounts = GearTrainSim::WrapShaftPosition(inputCounts);
    const GearAngles angles = GearTrainSim::AnglesAt(_shaftCounts);
    for (size_t i = 0u; i < ChipCount; i++)
    {
        _chips[i].Angle = angles[static_cast<EncoderRole>(i)];
    }
}

void Mt6701SlaveSim::AdvanceShaft(int32_t delta)
{
    const int64_t range = static_cast<int64_t>(GearTrainSim::ShaftRange);
    int64_t moved = static_cast<int64_t>(_shaftCounts) + delta;
    moved %= range;
    if (moved < 0)
    {
        moved += range;
    }
    SetShaftPosition(static_cast<uint32_t>(moved));
}

uint32_t Mt6701SlaveSim::ShaftPosition()
{
    return _shaftCounts;
}

void Mt6701SlaveSim::SelectChip(EncoderRole encoder, bool asserted)
{
    if (encoder >= EncoderRole::RoleCount)
    {
        return;
    }

    SimulatedChip& chip = _chips[RoleIndex(encoder)];
    if (asserted)
    {
        BuildFrame(chip);
        chip.ByteIndex = 0;
    }
    else
    {
        chip.ByteIndex = -1;
    }
}

uint8_t Mt6701SlaveSim::Transfer(EncoderRole encoder, uint8_t txByte)
{
    (void)txByte; /* SSI is unidirectional; MOSI is ignored by the chip */

    if (encoder >= EncoderRole::RoleCount)
    {
        return 0xFFu;
    }

    SimulatedChip& chip = _chips[RoleIndex(encoder)];
    if (chip.IsStuck)
    {
        return 0xFFu;
    }

    uint8_t rxByte = 0u;
    if (chip.ByteIndex >= 0 && chip.ByteIndex < Mt6701::BytesInFrame)
    {
        rxByte = static_cast<uint8_t>(chip.Frame >> (16 - 8 * chip.ByteIndex));
    }
    chip.ByteIndex++;
    return rxByte;
}

void Mt6701SlaveSim::SetAngle(EncoderRole encoder, uint16_t angle)
{
    if (encoder < EncoderRole::RoleCount)
    {
        _chips[RoleIndex(encoder)].Angle = angle & Mt6701::AngleMax;
    }
}

void Mt6701SlaveSim::SetTrackLoss(EncoderRole encoder, bool enabled)
{
    if (encoder < EncoderRole::RoleCount)
    {
        _chips[RoleIndex(encoder)].HasTrackLoss = enabled;
    }
}

void Mt6701SlaveSim::SetFieldStatus(EncoderRole encoder, uint8_t status)
{
    if (encoder < EncoderRole::RoleCount)
    {
        _chips[RoleIndex(encoder)].FieldStatus =
            static_cast<uint8_t>(status & Mt6701::StatusFieldMask);
    }
}

void Mt6701SlaveSim::SetCrcBroken(EncoderRole encoder, bool broken)
{
    if (encoder < EncoderRole::RoleCount)
    {
        _chips[RoleIndex(encoder)].IsCrcBroken = broken;
    }
}

void Mt6701SlaveSim::SetStuck(EncoderRole encoder, bool stuck)
{
    if (encoder < EncoderRole::RoleCount)
    {
        _chips[RoleIndex(encoder)].IsStuck = stuck;
    }
}
