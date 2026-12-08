/**
 * @file gear_decode.h
 * @brief Absolute multi-turn position from coprime gear tooth positions.
 *
 * The input shaft carries its own MT6701 (fine angle within one turn) and
 * each driven gear carries one (tooth counts in gear_config.h).  The driven
 * gears mesh with the sun, so their chips count the opposite way; the
 * decoder reverses them.  Because the driven counts are pairwise coprime,
 * in the sun's frame the tooth-position triple
 *
 *   position_i(N) = (N * GearConfig::InputTeeth / teeth_i) mod 1
 *
 * is unique for N in 0..GearConfig::TurnRange-1, so every sample set
 * decodes to the absolute multi-turn position -- no counters, no storage,
 * battery-free by construction (docs/architecture.md).  The first sample
 * after construction/Reset is the absolute CRT fix; later samples are
 * tracked by their continuous de-rotated tooth position against the turn
 * counts within GearConfig::MaxTurnsDelta of the last accepted one, so a
 * small mechanical error at a tooth-slot boundary cannot flip the decode.
 * A sample with no consistent candidate (misread gear, mixed-epoch sample)
 * is rejected and reported invalid.
 *
 * GearAngles (gear_config.h) holds one angle per EncoderRole, so the Sun
 * and each driven gear are addressed by role and cannot be reordered.
 */
#ifndef APP_GEAR_DECODE_H
#define APP_GEAR_DECODE_H

#include <cstdint>

#include "gear_config.h" /* EncoderRole, GearConfig, GearAngles */

struct GearPosition
{
    bool     IsValid; /* false: no plausible candidate matched the sample */
    uint16_t Turns;   /* whole input-shaft turns, 0 .. GearConfig::TurnRange-1 */
    uint16_t Angle;   /* fine angle within the turn, 0 .. Mt6701::AngleMax */
};

/**
 * Absolute multi-turn decoder.
 *
 * The constructor validates the configured tooth counts (pairwise coprime
 * among the driven gears and with the input count) and derives the CRT
 * spotlights; decoding stays disabled until that passes (Decode reports
 * invalid, and IsInitialized exposes the geometry check result to the
 * caller).
 */
class GearDecoder
{
public:
    GearDecoder();

    /** True when the configured tooth counts form a usable gear set. */
    bool IsInitialized() const;

    /**
     * True once a sample has been accepted as the absolute reference, i.e.
     * the slew guard has somewhere to measure from.  False after
     * construction/Reset() until the next accepted sample.
     */
    bool HasFix() const;

    /** Forget the tracking state; the next sample becomes the new reference. */
    void Reset();

    /**
     * Decode one set of four angle samples into the absolute position.
     * The sun angle is part of the solve: the driven gears also move with
     * the within-turn angle, so it is removed from their readings before
     * the tooth position is evaluated.
     * @param angles angle counts indexed by EncoderRole.
     * @return position; .IsValid is false when no turn count within
     *         GearConfig::MaxTurnsDelta of the previous accepted sample
     *         matches the measured tooth positions.  On rejection .Turns
     *         still carries the CRT's decoded-but-rejected count (do not
     *         use it) and .Angle echoes angles[EncoderRole::Sun].  The
     *         first sample after construction/reset is always accepted
     *         (absolute CRT).
     */
    GearPosition Decode(const GearAngles& angles);

private:
    bool ValidateGeometry();
    void CaptureToothPosition(const GearAngles& angles);
    void AdvanceToothPosition(int32_t delta);
    bool MatchCandidateTurns(const GearAngles& angles, int32_t& delta,
                             uint16_t& turns) const;

    bool     _initialized;
    uint16_t _lastAcceptedTurns;
    bool     _hasPreviousReading;

    /* Sun-de-rotated tooth position of each driven gear at the last accepted
     * sample, in 1/CountsPerTurn tooth units reduced to that gear's tooth
     * period.  The tracker advances these by InputTeeth * CountsPerTurn per
     * whole input turn and matches the measured tooth position against
     * them. */
    int32_t _toothPosition[GearConfig::DrivenCount];

    /* CRT spotlights: 1 modulo their own gear's tooth count, 0 modulo the
     * other two; built in the constructor. */
    uint16_t _spotlights[GearConfig::DrivenCount];

    /* inverse(InputTeeth) modulo TurnRange: turns the CRT's input-teeth
     * count into input revolutions. */
    uint16_t _inputTeethInverse;
};

#endif /* APP_GEAR_DECODE_H */
