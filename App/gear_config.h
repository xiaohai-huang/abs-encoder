/**
 * @file gear_config.h
 * @brief Compile-time mechanical configuration of the multi-turn gear train.
 *
 * This is the only file to touch when the gearbox changes: edit the tooth
 * counts, rebuild, reflash.  The decoder is configuration-agnostic; any
 * driven tooth set works as long as the counts stay pairwise coprime with
 * each other and with the input count (enforced by GearDecoder's
 * constructor), and their product fits the turn field (enforced here, at
 * compile time).
 */
#ifndef APP_GEAR_CONFIG_H
#define APP_GEAR_CONFIG_H

#include <cstddef>
#include <cstdint>

/**
 * The four MT6701 roles; every other file references encoders by these
 * names, never by raw index.  The electrical association (CSN label and
 * SPI bus per role) is declared once in the wiring table of hal_stm32.cpp,
 * keyed by this enum:
 *
 *   role   wheel        teeth  CSN   bus
 *   -----  -----------  -----  ----  ----
 *   Sun    sun gear     13     CSN1  SPI1
 *   Gear1  driven gear  17     CSN2  SPI1
 *   Gear2  driven gear  19     CSN3  SPI2
 *   Gear3  driven gear  23     CSN4  SPI2
 *
 * Note that no CSN number matches its gear number: CSN1 is the Sun and
 * CSN2..CSN4 are Gear1..Gear3.  Bus grouping: Sun + Gear1 on SPI1,
 * Gear2 + Gear3 on SPI2.
 */
enum class EncoderRole : uint8_t
{
    Sun = 0,
    Gear1,
    Gear2,
    Gear3,
    RoleCount
};

/** One value per encoder role, indexed by EncoderRole. */
template <typename T> struct RoleArray
{
    T Values[static_cast<size_t>(EncoderRole::RoleCount)];

    T& operator[](EncoderRole role)
    {
        return Values[static_cast<size_t>(role)];
    }

    const T& operator[](EncoderRole role) const
    {
        return Values[static_cast<size_t>(role)];
    }
};

/** One raw angle sample per role, in MT6701 counts (0..AngleMax). */
using GearAngles = RoleArray<uint16_t>;

/** Compile-time mechanical geometry; see the role table above. */
namespace GearConfig
{
/** Teeth on the input (sun) shaft; the Sun encoder reads it directly
 *  (1:1). */
constexpr uint16_t InputTeeth = 13u;

/** Driven tooth counts, indexed by driven-gear position (Gear1..Gear3).
 *  They must stay pairwise coprime with each other and with InputTeeth;
 *  GearDecoder validates that at construction. */
constexpr uint16_t DrivenTeethCounts[] = {17u, 19u, 23u};
constexpr size_t DrivenCount =
    sizeof(DrivenTeethCounts) / sizeof(DrivenTeethCounts[0]);

static_assert(static_cast<size_t>(EncoderRole::RoleCount) == DrivenCount + 1u,
              "Expected the Sun role plus one role per driven gear");

/** Role of driven gear `drivenIndex` (0 -> Gear1, 1 -> Gear2, ...). */
constexpr EncoderRole DrivenRole(size_t drivenIndex)
{
    return static_cast<EncoderRole>(static_cast<size_t>(EncoderRole::Gear1) +
                                    drivenIndex);
}

/** Teeth on `role`; `role` must be one of the four wheel roles. */
constexpr uint16_t TeethForRole(EncoderRole role)
{
    return (role == EncoderRole::Sun)
               ? InputTeeth
               : DrivenTeethCounts[static_cast<size_t>(role) - 1u];
}

/**
 * Width (bits) of the turn-count field.  Must hold TurnRange, the LCM of
 * the driven counts -- their product while pairwise coprime.  The 13-bit
 * geometry below is the architecture's "multi-turn memory" (8192 states,
 * 10% margin over the 7429-turn range; docs/architecture.md).
 */
constexpr uint16_t TurnFieldBits = 13u;

constexpr uint32_t TurnRange =
    static_cast<uint32_t>(DrivenTeethCounts[0]) * DrivenTeethCounts[1] *
    DrivenTeethCounts[2];

static_assert(TurnRange <= (1u << TurnFieldBits),
              "TurnRange does not fit the TurnFieldBits turn field");

/**
 * Maximum plausible position change between two samples, in turns.  The
 * tracker in GearDecoder only considers candidate turn counts within this
 * window; a misread gear matches none of them (one tooth of slip is a
 * multiple of the other gears' product -- hundreds of turns -- away), so
 * it is rejected.  Sized for the worst-case shaft speed at the 1 kHz
 * sample cadence (TIM2.ARR in CubeMX, tim.c): 1 turn per 1 ms sample
 * allows 1000 turns/s (~360,000 deg/s).
 */
constexpr uint16_t MaxTurnsDelta = 1u;
} // namespace GearConfig

#endif /* APP_GEAR_CONFIG_H */
