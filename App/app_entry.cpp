/**
 * @file app_entry.cpp
 * @brief Firmware entry glue: bridges the CubeMX-generated main.c (C) to
 *        the C++ application logic (Mt6701, GearDecoder, PositionRegister).
 *
 * Owns the firmware's application state: the latest successful angle
 * sample per encoder role and the absolute-position decoder.  The I2C
 * register map (positionRegister, i2c_pos.cpp) is shared with the I2C
 * transport in hal_stm32.cpp; publication is wrapped in the HAL critical
 * section so an address-match read cannot mix two samples.
 */
#include "app_entry.h"

#include "hal.h"
#include "mt6701.h"
#include "gear_decode.h"
#include "i2c_pos.h"

/* Latest successful angle sample per role; a failed read keeps the field
 * from the previous successful one (see ReadWheel). */
static GearAngles _sampleAngles;

static GearDecoder _gearDecoder;

/* Last decoded position; while no sample has been accepted yet (or every
 * read of this sample failed) the map publishes it as-is, flagged invalid. */
static GearPosition _lastPosition;

/**
 * Read one wheel over SSI and translate the outcome for the I2C map:
 * the angle lands in `_sampleAngles[role]` only when the read succeeded
 * (a failed read keeps the previous one), while `results[role]` always
 * carries the cause and the raw chip status -- magnetic fault (frame was
 * intact, the chip complained about the magnet) vs no valid frame (CRC-6
 * failed every retry) -- so the diagnostics block can say why, not just
 * that.
 */
static void ReadWheel(EncoderRole role, PositionRegister::ReadResults& results)
{
    Mt6701Sample sample;
    const int    readResult = Mt6701::ReadSample(hal, role, sample);
    PositionRegister::ReadResult& result = results[role];

    result.MgStatus = sample.Status;
    if (readResult == Mt6701::Ok)
    {
        _sampleAngles[role] = sample.Angle;
        result.Cause = PositionRegister::CauseOk;
    }
    else
    {
        result.Cause = (readResult == Mt6701::ErrFault)
                           ? PositionRegister::CauseMagnetic
                           : PositionRegister::CauseNoFrame;
    }
}

/** True when every wheel in this sample was read successfully. */
static bool AllWheelsRead(const PositionRegister::ReadResults& results)
{
    for (uint8_t index = 0u; index < PositionRegister::WheelCount; index++)
    {
        if (results[static_cast<EncoderRole>(index)].Cause !=
            PositionRegister::CauseOk)
        {
            return false;
        }
    }
    return true;
}

extern "C" int AppInit(void)
{
    hal.Init();
    if (!_gearDecoder.IsInitialized())
    {
        return 0; /* gear config invalid, see App/gear_config.h */
    }
    return 1;
}

extern "C" void AppReset(void)
{
    _gearDecoder.Reset();
    _sampleAngles = GearAngles{};
    _lastPosition = GearPosition{};
    hal.EnterCritical();
    positionRegister.Init();
    hal.ExitCritical();
}

extern "C" void AppProcessSample(void)
{
    PositionRegister::ReadResults results = {};
    ReadWheel(EncoderRole::Sun, results);
    ReadWheel(EncoderRole::Gear1, results);
    ReadWheel(EncoderRole::Gear2, results);
    ReadWheel(EncoderRole::Gear3, results);

    /* The first accepted sample becomes the absolute reference, so it must
       be complete: at power-up a failed read still holds zero in
       _sampleAngles, and decoding that mix would lock the slew guard onto a
       bogus position and reject every later (correct) sample.  Once a fix
       exists, a held angle is fine -- it is at most one sample old, the map
       flags the failed read, and the tracker still rejects a bad decode. */
    if (AllWheelsRead(results) || _gearDecoder.HasFix())
    {
        _lastPosition = _gearDecoder.Decode(_sampleAngles);
    }

    /* Publish one complete snapshot: the transport ISR reads the map while
     * this runs, so exclude it for the few stores (app_entry.h, i2c_pos.h). */
    hal.EnterCritical();
    positionRegister.Update(_lastPosition, _sampleAngles, results);
    hal.ExitCritical();
}
