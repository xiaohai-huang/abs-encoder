/**
 * @file gear_decode.cpp
 * @brief Multi-turn position decoder using three driven gears (tooth counts
 *        are declared in gear_config.h).
 *
 * HOW IT WORKS (plain language):
 *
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
 *      That mixes the useful N with the already-known theta; subtract
 *      theta's share, InputTeeth * theta (the Sun encoder supplies theta),
 *      and round to the nearest tooth.  What remains is the number of input
 *      teeth passed during whole turns, modulo the gear's own tooth count:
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
 *   4. Reject physically impossible jumps (slew guard).
 *
 * Worked example with the numbers in gear_config.h (13 input teeth; driven
 * gears 17/19/23; 16384 counts per turn; M = 7429).  Put the input at 3.25
 * turns: N = 3, theta = 0.25, and the Sun encoder reads 4096 counts.  All
 * three gears are pushed by 13 * 3.25 = 42.25 teeth, so their own angles are
 * 42.25 mod 17/19/23 = 8.25/4.25/19.25 pitches, which their sensors report
 * as about 7951/3665/13713 counts.  Removing theta's share turns those into
 * tooth numbers 5/1/16 -- the same 39 input teeth seen mod 17/19/23.  The
 * CRT sum is 39, and 39 * inverse(13, 7429) mod 7429 = 3, recovering N = 3.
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
 * Tooth number of one driven gear: the gear's measured angle, converted to
 * tooth pitches, with the Sun encoder's within-turn share removed, then
 * rounded to the nearest tooth.  Without the subtraction the fraction of the
 * current input turn would be mistaken for whole turns (see the file
 * overview).
 *
 * Example: rawSensorCount 7951 on a 17-tooth gear with sunSensorCount 4096
 * (quarter turn) gives 7951 * 17 - 13 * 4096 = 81,919; dividing by 16384 and
 * rounding yields tooth 5.
 *
 * The code stays integer and divides by CountsPerTurn only once, at the end:
 * `rawSensorCount * teeth` is the pitch value times CountsPerTurn, and the
 * sun count is scaled the same way (one sun turn advances every driven gear
 * by InputTeeth teeth), so subtracting the two terms is exact.
 */
static uint16_t ComputeToothNumber(uint16_t rawSensorCount, uint16_t teeth,
                                   uint16_t sunSensorCount)
{
    const int32_t countsPerTurn =
        static_cast<int32_t>(Mt6701::CountsPerTurn);
    int32_t toothOffset =
        static_cast<int32_t>(rawSensorCount) * teeth -
        static_cast<int32_t>(GearConfig::InputTeeth) * sunSensorCount;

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

    /* Decode the absolute turn count; the sun angle strips the driven gears'
     * within-turn motion before the CRT. */
    uint16_t currentTurns =
        ComputeAbsoluteTurns(angles, _spotlights, _inputTeethInverse);
    result.Turns = currentTurns;

    /* Step 4: Slew guard — reject physically impossible jumps */
    if (_hasPreviousReading)
    {
        uint32_t forwardDistance =
            (currentTurns + GearConfig::TurnRange - _lastAcceptedTurns) %
            GearConfig::TurnRange;

        /* Use shortest circular distance */
        uint32_t shortestDistance = forwardDistance;
        if (shortestDistance > GearConfig::TurnRange / 2u)
        {
            shortestDistance = GearConfig::TurnRange - shortestDistance;
        }

        if (shortestDistance > GearConfig::MaxTurnsDelta)
        {
            /* Implausible jump — likely a sensor misread. Tracking stays on
             * the last accepted turn count; the caller sees IsValid false. */
            return result;
        }
    }

    /* Accept this reading */
    _lastAcceptedTurns = currentTurns;
    _hasPreviousReading = true;
    result.IsValid = true;
    return result;
}
