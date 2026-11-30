/**
 * @file mt6701.h
 * @brief MT6701 (MagnTek) SSI protocol layer.
 *
 * The sensor speaks a 24-bit frame (3 bytes, MSB first; the datasheet shows
 * CLK idling high, but mode 1 -- CPOL=0, CPHA=1 -- is what the working
 * reference drivers use and matches the CubeMX SPI1/SPI2 config):
 *   bits 23..10  14-bit angle (0..16383 = 0..360 deg)
 *   bit  9       track loss (Mg[3])
 *   bits 8..6    status (Mg[2:0]); only Mg[1:0] (field strength) is checked,
 *                Mg[2] (push button) is not used by this firmware
 *   bits 5..0    CRC-6 (see Mt6701::ComputeCrc6)
 *
 * Every call is indexed by encoder role (EncoderRole in gear_config.h):
 * Sun is the input shaft, Gear1..3 the driven gears.  On this board
 * Sun/Gear1 share SPI1 (CSN1/CSN2) and Gear2/Gear3 share SPI2 (CSN3/CSN4);
 * the role maps to bus and CS in the HAL backends (wiring table in
 * hal_stm32.cpp).  The frame layout is private to this class; EncodeFrame
 * exposes frame construction for tests and the simulated chips.
 */
#ifndef APP_MT6701_H
#define APP_MT6701_H

#include <cstdint>

#include "gear_config.h" /* EncoderRole: which wheel each MT6701 reads */

class Hal; /* platform backend, defined in hal.h; the MT6701 protocol only
              needs the SPI/clock/delay surface at call time */

struct Mt6701Sample
{
    uint16_t Angle; /* 0..16383 */

    /** Raw chip status (Mg[3:0]) of the frame that decided this read: the
     *  frame that succeeded, or the last CRC-valid frame that reported a
     *  fault.  FrameStatusUnknown when no frame passed CRC-6 -- there is
     *  then no trustworthy status to report (the read returns
     *  ErrNoValidFrame).  Published on the host port as the diagnostics
     *  block's mg byte (docs/i2c.md). */
    uint8_t Status;
};

/** MT6701 SSI protocol layer; stateless, all calls are static. */
class Mt6701
{
public:
    static constexpr uint16_t AngleMax     = 16383u;
    static constexpr uint32_t CountsPerTurn = AngleMax + 1u; /* 16384 */
    static constexpr int      BytesInFrame  = 3; /* one 24-bit SSI frame */

    /** Frame status bit masks (Mg[3:0], shifted down to a byte). */
    static constexpr uint8_t StatusTrackLossMask  = 0x08u; /* Mg[3]: loss of track */
    static constexpr uint8_t StatusPushButtonMask = 0x04u; /* Mg[2]: unused here */
    static constexpr uint8_t StatusFieldMask      = 0x03u; /* Mg[1:0]: field strength */

    /**
     * Read one angle frame with status validation and retries.
     * @param hal     platform backend (SPI + clock + delay)
     * @param encoder encoder role (Sun, Gear1..3)
     * @param sample  receives the resolved angle and the chip status of
     *                the frame that decided the read (sample.Status;
     *                FrameStatusUnknown when no frame passed CRC-6)
     * @return 0 on success, -1 if the chip reports a fault (track loss /
     *         bad field status), -2 if no valid frame arrived in time.
     */
    static int ReadSample(Hal& hal, EncoderRole encoder, Mt6701Sample& sample);

    /**
     * Build one 24-bit SSI frame (angle, status and CRC) for tests and the
     * simulated chips.  `angle` and `status` are masked to their fields;
     * the return value is the frame as an MSB-first 24-bit word.
     */
    static uint32_t EncodeFrame(uint16_t angle, uint8_t status);

    /**
     * CRC-6 over the 18 data bits (angle + status), returned in the low
     * 6 bits.  Polynomial X^6+X+1 (0x43), initial value 0, no final XOR,
     * MSB first -- per datasheet Rev 1.8, SSI section, and confirmed against
     * real silicon (docs/MT6701.md).  Every frame is validated with it.
     */
    static uint8_t ComputeCrc6(const uint8_t frame[BytesInFrame]);

    static constexpr int Ok             = 0;
    static constexpr int ErrFault       = -1; /* chip reported track loss / bad field */
    static constexpr int ErrNoValidFrame = -2; /* bad role, or retries exhausted */

    /** Mt6701Sample::Status when no frame passed CRC-6: the chips only
     *  ever shift out a 4-bit status, so 0xFF cannot be a real one. */
    static constexpr uint8_t FrameStatusUnknown = 0xFFu;

private:
    static constexpr int  MaxReadRetries         = 3;
    static constexpr int  RetryDelayMicroseconds = 10;
    static constexpr uint8_t Crc6Polynomial      = 0x43u;

    /* 24-bit SSI frame field layout (MSB first, per file header):
     *   bits 23..10 angle, bits 9..6 status, bits 5..0 CRC-6.
     * Field shifts point at each field's low bit; masks are (1<<bits)-1. */
    static constexpr int  BitsInByte       = 8;
    static constexpr int  AngleFieldBits   = 14;
    static constexpr int  StatusFieldBits  = 4;
    static constexpr int  CrcFieldBits     = 6;
    static constexpr int  AngleFieldShift  = StatusFieldBits + CrcFieldBits;
    static constexpr int  StatusFieldShift = CrcFieldBits;
    static constexpr int  CrcTopBitShift   = CrcFieldBits - 1;
    static constexpr uint16_t AngleFieldMask =
        static_cast<uint16_t>((1u << AngleFieldBits) - 1u);
    static constexpr uint8_t RawStatusMask =
        static_cast<uint8_t>((1u << StatusFieldBits) - 1u);
    static constexpr uint8_t CrcFieldMask =
        static_cast<uint8_t>((1u << CrcFieldBits) - 1u);

    /** Raw 24-bit frame access without validation (ReadSample only). */
    static void ReadFrame(Hal& hal, EncoderRole encoder,
                          uint8_t frame[BytesInFrame]);

    static uint8_t UpdateCrc6(uint8_t crc, uint8_t frameByte, int bitCount);
};

#endif /* APP_MT6701_H */
