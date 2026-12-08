/**
 * @file gear_decode.cpp
 * @brief Multi-turn position decoder using three driven gears (tooth counts
 *        are declared in gear_config.h).
 *
 * HOW IT WORKS (plain language):
 *   The input shaft sits at N whole turns plus a fraction theta of the
 *   current turn.  N is what the decoder must find; theta is read directly
 *   by the Sun encoder.  Each driven gear is a clock that shows only a
 *   remainder of N, and the three remainders together pin N down.
 *
 *   1. One gear at a time.  Each MT6701 reports its gear's angle as a count
 *      in [0, CountsPerTurn).  Dividing by CountsPerTurn gives the fraction
 *      of a turn; multiplying by the gear's tooth count gives tooth pitches
 *      (a full turn is `teeth` pitches) -- how many of its own teeth have
 *      rolled past the mesh point.
 *
 *      One full input turn feeds InputTeeth teeth through the mesh, so over
 *      N + theta turns the gear is pushed by InputTeeth * (N + theta) teeth.
 *      A driven gear meshes with the sun, though, so it turns -- and its
 *      MT6701 counts -- in the opposite direction; the decoder reverses that
 *      reading first.  Then it subtracts theta's share, InputTeeth * theta
 *      (the Sun encoder supplies theta), and rounds to the nearest tooth.
 *      What remains is the number of input teeth passed during whole turns,
 *      modulo the gear's own tooth count:
 *
 *        tooth_i = (N * InputTeeth) mod teeth_i
 *
 *   2. The Chinese Remainder Theorem combines the three tooth numbers into
 *      the unique number of input teeth that have passed, modulo the turn
 *      range M (the product of the three tooth counts).  With spotlights
 *      e_i -- 1 modulo teeth_i, 0 modulo the other two -- the CRT is one
 *      weighted sum:
 *
 *        y = (sum tooth_i * e_i) mod M
 *
 *   3. y counts input teeth, so one modular multiply turns it into input
 *      turns; the multiplier is inverse(InputTeeth mod M):
 *
 *        N = y * inverse(InputTeeth, M) mod M
 *
 *      That CRT solve is the absolute fix at power-up/reset.  While the
 *      shaft is tracked, the decoder compares the continuous de-rotated
 *      tooth position (which advances InputTeeth teeth per input turn)
 *      against the candidate turn counts within the slew limit.  This
 *      follows the shaft through tooth-slot rounding boundaries, where a
 *      small mechanical error would make the rounded CRT jump by hundreds
 *      of turns; a one-tooth misread is a whole tooth away and is still
 *      rejected.
 *
 * Worked example with the numbers in gear_config.h (13 input teeth; driven
 * gears 17/19/23; 16384 counts per turn; M = 7429).  Put the input at 3.25
 * turns: N = 3, theta = 0.25, and the Sun encoder reads 4096 counts.  All
 * three gears are pushed by 13 * 3.25 = 42.25 teeth, so reversed into the
 * sun's frame their tooth positions are 42.25 mod 17/19/23 =
 * 8.25/4.25/19.25 pitches (the chips themselves count the opposite way; see
 * ComputeToothPosition).
 * Removing theta's share (13 * 0.25 = 3.25 teeth) leaves 39 input teeth,
 * which is 5/1/16 mod 17/19/23.  The CRT sum is 39, and
 * 39 * inverse(13, 7429) mod 7429 = 3, recovering N = 3.
 */
#include "gear_decode.h"

#include <cstddef>

#include "mt6701.h" /* Mt6701::CountsPerTurn */

/* ---------- Math helpers ---------- */

static uint32_t GreatestCommonDivisor(uint32_t first, uint32_t second)
{
    while (second != 0u)
    {
        uint32_t remainder = first % second;
        first = second;
        second = remainder;
    }
    return first;
}

/**
 * Modular inverse of 'number' mod 'modulus' via the extended Euclidean
 * algorithm.  Returns 0 when no inverse exists (not coprime).
 */
static uint16_t ComputeModularInverse(uint32_t number, uint32_t modulus)
{
    int32_t modulusSigned = static_cast<int32_t>(modulus);
    int32_t oldRemainder = static_cast<int32_t>(number % modulus);
    int32_t remainder = modulusSigned;
    int32_t oldCoefficient = 1; /* coefficient of 'number' in oldRemainder */
    int32_t coefficient = 0;

    while (remainder != 0)
    {
        int32_t quotient = oldRemainder / remainder;

        int32_t nextRemainder = oldRemainder - quotient * remainder;
        oldRemainder = remainder;
        remainder = nextRemainder;

        int32_t nextCoefficient = oldCoefficient - quotient * coefficient;
        oldCoefficient = coefficient;
        coefficient = nextCoefficient;
    }

    if (oldRemainder != 1)
    {
        return 0u; /* not coprime */
    }
    return static_cast<uint16_t>(
        (oldCoefficient % modulusSigned + modulusSigned) % modulusSigned);
}

/**
 * CRT spotlight for one driven gear: the number that is congruent to 1
 * modulo that gear's teeth and to 0 modulo the other gears' tooth counts.
 *
 *   e = (M / teeth) * inverse(M / teeth mod teeth)
 *
 * M / teeth already contains the other tooth counts, so it vanishes on their
 * clocks; multiplying by its inverse makes it read 1 on its own.
 *
 * Example (M = 7429): for teeth = 17, M / 17 = 437, 437 mod 17 = 12, whose
 * inverse is 10, so e = 4370 -- which is 1 mod 17 and 0 mod 19 and mod 23.
 */
static uint16_t ComputeSpotlight(uint16_t teeth)
{
    uint32_t cofactor = GearConfig::TurnRange / teeth;
    uint16_t inverse = ComputeModularInverse(cofactor, teeth);

    /* inverse < teeth, so cofactor * inverse < M: already reduced. */
    return static_cast<uint16_t>(cofactor * inverse);
}

/**
 * Sun-de-rotated tooth position of one driven gear, before rounding: the raw
 * angle scaled by the gear's teeth with the sun's within-turn motion removed,
 * in 1/CountsPerTurn tooth units.  Without the subtraction, the fraction of
 * the current turn that the driven gears have already travelled would be
 * mistaken for whole turns (see the file overview).
 *
 * The chip counts the driven gear in the direction the gear physically
 * turns: opposite to the sun (external mesh).  Negating the raw count puts
 * the wheel back in the sun's frame, so the scaled tooth position grows with
 * the input position instead of running away from it.  Then the sun
 * contributes InputTeeth * sunSensorCount of the same 1/CountsPerTurn tooth
 * units, because one sun turn advances every driven gear by InputTeeth
 * teeth.
 *
 * The tooth position advances by exactly 13 * CountsPerTurn per whole input
 * turn and is independent of the within-turn angle, which makes it the
 * quantity the tracker compares against the last accepted position.
 *
 * The code stays integer and divides by CountsPerTurn only once, at the end:
 * `rawSensorCount * teeth` is the pitch value times CountsPerTurn, and the
 * sun count is scaled the same way, so subtracting the two terms is exact.
 */
static int32_t ComputeToothPosition(uint16_t rawSensorCount, uint16_t teeth,
                                    uint16_t sunSensorCount)
{
    return -static_cast<int32_t>(rawSensorCount) * teeth -
           static_cast<int32_t>(GearConfig::InputTeeth) * sunSensorCount;
}

/**
 * One driven gear's tooth number: the tooth position rounded to the nearest
 * tooth.  Used by the absolute (CRT) solve, which has no previous position to
 * compare against.
 *
 * Example: rawSensorCount 8433 on a 17-tooth gear with sunSensorCount 4096
 * (quarter turn) gives -8433 * 17 - 13 * 4096 = -196,609; dividing by 16384
 * and rounding yields -12, i.e. tooth 5 after wrapping.
 */
static uint16_t ComputeToothNumber(uint16_t rawSensorCount, uint16_t teeth,
                                   uint16_t sunSensorCount)
{
    const int32_t countsPerTurn =
        static_cast<int32_t>(Mt6701::CountsPerTurn);
    int32_t toothOffset =
        ComputeToothPosition(rawSensorCount, teeth, sunSensorCount);

    /* Round to the nearest tooth (half away from zero), then wrap into
     * [0, teeth): a reading at the top of the circle maps to tooth 0. */
    int32_t halfSensorRange = countsPerTurn / 2;
    int32_t toothNumber;
    if (toothOffset >= 0)
    {
        toothNumber = (toothOffset + halfSensorRange) / countsPerTurn;
    }
    else
    {
        toothNumber = -((-toothOffset + halfSensorRange) / countsPerTurn);
    }

    toothNumber %= teeth;
    if (toothNumber < 0)
    {
        toothNumber += teeth;
    }
    return static_cast<uint16_t>(toothNumber);
}

/** Reduce a tooth position into [0, period). */
static int32_t ReduceToothPosition(int32_t position, int32_t period)
{
    position %= period;
    return (position < 0) ? position + period : position;
}

/** Reduce a tooth-position difference into (-period/2, period/2]. */
static int32_t WrapToothPositionDifference(int32_t difference, int32_t period)
{
    difference %= period;
    if (difference > period / 2)
    {
        difference -= period;
    }
    else if (difference < -(period / 2))
    {
        difference += period;
    }
    return difference;
}

/* Tracking tolerance, in tooth-position units: half a tooth.  The measured
 * tooth position must stay within this of the tooth position predicted for a
 * candidate turn count.  One input turn shifts every gear's tooth position by
 * InputTeeth (13) teeth, so the wrong candidate is at least four teeth away;
 * a one-tooth sensor slip is a full tooth away.  Half a tooth absorbs the
 * mechanical error produced by backlash and magnet seating without confusing
 * either. */
static constexpr int32_t ToothPositionTolerance =
    static_cast<int32_t>(Mt6701::CountsPerTurn) / 2;

/**
 * Convert the four role-indexed sensor readings into an absolute sun-gear
 * turn count.
 *
 * @param angles            Raw encoder counts by role (0..16383).
 * @param spotlights        Precomputed CRT spotlights, indexed by
 *                          driven-gear position.
 * @param inputTeethInverse inverse(InputTeeth) modulo TurnRange.
 * @return Absolute turn count in [0, GearConfig::TurnRange).
 */
static uint16_t ComputeAbsoluteTurns(
    const GearAngles& angles,
    const uint16_t spotlights[GearConfig::DrivenCount],
    uint16_t inputTeethInverse)
{
    const uint16_t sunSensorCount = angles[EncoderRole::Sun];

    /* CRT: weight each tooth number by its gear's spotlight and add.  On
     * gear i's own clock the other spotlights are 0 and its own is 1, so
     * the sum reads tooth number i there -- all three clues at once. */
    uint32_t inputTeethPassed = 0u;
    for (size_t i = 0u; i < GearConfig::DrivenCount; i++)
    {
        const EncoderRole role = GearConfig::DrivenRole(i);
        const uint16_t toothNumber =
            ComputeToothNumber(angles[role], GearConfig::DrivenTeethCounts[i],
                               sunSensorCount);
        inputTeethPassed += static_cast<uint32_t>(toothNumber) * spotlights[i];
    }
    inputTeethPassed %= GearConfig::TurnRange;

    /* The sum counts input teeth; dividing by the input tooth count gives
     * turns.  InputTeeth is coprime with the range, so the division is an
     * exact modular multiply. */
    return static_cast<uint16_t>(inputTeethPassed * inputTeethInverse %
                                 GearConfig::TurnRange);
}

/* ---------- GearDecoder ---------- */

GearDecoder::GearDecoder()
    : _initialized(false)
    , _lastAcceptedTurns(0u)
    , _hasPreviousReading(false)
    , _toothPosition{}
    , _spotlights{}
    , _inputTeethInverse(0u)
{
    _initialized = ValidateGeometry();
    if (!_initialized)
    {
        return;
    }

    /* Geometry fixed at compile time: derive the CRT weights once. */
    for (size_t i = 0u; i < GearConfig::DrivenCount; i++)
    {
        _spotlights[i] = ComputeSpotlight(GearConfig::DrivenTeethCounts[i]);
    }
    _inputTeethInverse =
        ComputeModularInverse(GearConfig::InputTeeth, GearConfig::TurnRange);
}

bool GearDecoder::IsInitialized() const
{
    return _initialized;
}

bool GearDecoder::HasFix() const
{
    return _hasPreviousReading;
}

bool GearDecoder::ValidateGeometry()
{
    for (size_t i = 0u; i < GearConfig::DrivenCount; i++)
    {
        /* CRT moduli: every pair of driven gears must be coprime. */
        for (size_t j = i + 1u; j < GearConfig::DrivenCount; j++)
        {
            if (GreatestCommonDivisor(GearConfig::DrivenTeethCounts[i],
                                      GearConfig::DrivenTeethCounts[j]) != 1u)
            {
                return false;
            }
        }
        /* The final division by the input count needs it invertible too:
         * coprime with every driven count (and so with their product). */
        if (GreatestCommonDivisor(GearConfig::InputTeeth,
                                  GearConfig::DrivenTeethCounts[i]) != 1u)
        {
            return false;
        }
    }
    return true;
}

void GearDecoder::Reset()
{
    _hasPreviousReading = false;
}

/** Record the tooth position of every driven gear at an accepted sample. */
void GearDecoder::CaptureToothPosition(const GearAngles& angles)
{
    const uint16_t sunSensorCount = angles[EncoderRole::Sun];
    for (size_t i = 0u; i < GearConfig::DrivenCount; i++)
    {
        const uint16_t teeth = GearConfig::DrivenTeethCounts[i];
        const int32_t  period = static_cast<int32_t>(teeth) *
                               static_cast<int32_t>(Mt6701::CountsPerTurn);
        _toothPosition[i] = ReduceToothPosition(
            ComputeToothPosition(angles[GearConfig::DrivenRole(i)], teeth,
                                 sunSensorCount),
            period);
    }
}

/** Move the recorded tooth position forward by `delta` whole input turns. */
void GearDecoder::AdvanceToothPosition(int32_t delta)
{
    const int32_t advance =
        static_cast<int32_t>(GearConfig::InputTeeth) * delta *
        static_cast<int32_t>(Mt6701::CountsPerTurn);
    for (size_t i = 0u; i < GearConfig::DrivenCount; i++)
    {
        const int32_t period = static_cast<int32_t>(
                                   GearConfig::DrivenTeethCounts[i]) *
                               static_cast<int32_t>(Mt6701::CountsPerTurn);
        _toothPosition[i] =
            ReduceToothPosition(_toothPosition[i] + advance, period);
    }
}

/**
 * Find the turn count within GearConfig::MaxTurnsDelta of the last accepted
 * one whose predicted driven-gear tooth positions match this sample.  Returns
 * false when no candidate is consistent (a misread or a stale wheel).
 */
bool GearDecoder::MatchCandidateTurns(const GearAngles& angles, int32_t& delta,
                                      uint16_t& turns) const
{
    const uint16_t sunSensorCount = angles[EncoderRole::Sun];
    const int32_t  maxDelta = static_cast<int32_t>(GearConfig::MaxTurnsDelta);
    bool           found = false;
    int32_t        bestWorstError = 0;

    for (int32_t candidateDelta = -maxDelta; candidateDelta <= maxDelta;
         candidateDelta++)
    {
        int32_t worstError = 0;
        for (size_t i = 0u; i < GearConfig::DrivenCount; i++)
        {
            const uint16_t teeth = GearConfig::DrivenTeethCounts[i];
            const int32_t  period = static_cast<int32_t>(teeth) *
                                   static_cast<int32_t>(Mt6701::CountsPerTurn);
            const int32_t predictedPosition =
                _toothPosition[i] +
                static_cast<int32_t>(GearConfig::InputTeeth) *
                    candidateDelta *
                    static_cast<int32_t>(Mt6701::CountsPerTurn);
            const int32_t measuredPosition = ComputeToothPosition(
                angles[GearConfig::DrivenRole(i)], teeth, sunSensorCount);
            const int32_t positionError = WrapToothPositionDifference(
                measuredPosition - predictedPosition, period);
            const int32_t magnitude =
                (positionError < 0) ? -positionError : positionError;
            if (magnitude > worstError)
            {
                worstError = magnitude;
            }
        }
        if (worstError <= ToothPositionTolerance &&
            (!found || worstError < bestWorstError))
        {
            found = true;
            bestWorstError = worstError;
            delta = candidateDelta;

            int32_t candidate = static_cast<int32_t>(_lastAcceptedTurns) +
                                candidateDelta;
            candidate %= static_cast<int32_t>(GearConfig::TurnRange);
            if (candidate < 0)
            {
                candidate += static_cast<int32_t>(GearConfig::TurnRange);
            }
            turns = static_cast<uint16_t>(candidate);
        }
    }
    return found;
}

GearPosition GearDecoder::Decode(const GearAngles& angles)
{
    GearPosition result;
    result.IsValid = false;
    result.Turns = 0u;
    result.Angle = angles[EncoderRole::Sun];

    if (!_initialized)
    {
        return result;
    }

    /* The CRT solve is the absolute answer; while there is no reference it
     * is also the position, and after tracking fails .Turns still carries
     * this rejected decode for the register map. */
    const uint16_t currentTurns =
        ComputeAbsoluteTurns(angles, _spotlights, _inputTeethInverse);
    result.Turns = currentTurns;

    if (!_hasPreviousReading)
    {
        /* Absolute fix: this sample is the reference. */
        _lastAcceptedTurns = currentTurns;
        _hasPreviousReading = true;
        CaptureToothPosition(angles);
        result.IsValid = true;
        return result;
    }

    /* Track the continuous tooth position within the slew limit.  Unlike the
     * rounded tooth numbers, it does not jump when a gear's tooth position
     * sits on a slot boundary and mechanical play tips it across. */
    int32_t  acceptedDelta = 0;
    uint16_t acceptedTurns = _lastAcceptedTurns;
    if (MatchCandidateTurns(angles, acceptedDelta, acceptedTurns))
    {
        _lastAcceptedTurns = acceptedTurns;
        AdvanceToothPosition(acceptedDelta);
        result.Turns = acceptedTurns;
        result.IsValid = true;
    }
    return result;
}
