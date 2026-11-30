/**
 * @file sim_util.h
 * @brief Small shared helpers for the PC simulation tools: role names and
 *        parsing, cause names, and little-endian register reads.
 *
 * Header-only so both the interactive console and the web GUI stay in
 * sync with the firmware's EncoderRole/wire order without duplicating
 * switch tables.
 */
#ifndef SIM_SIM_UTIL_H
#define SIM_SIM_UTIL_H

#include <cstdint>
#include <cstring>

#include "gear_config.h" /* EncoderRole */
#include "i2c_pos.h"     /* PositionRegister cause values */

inline const char* RoleName(EncoderRole role)
{
    switch (role)
    {
    case EncoderRole::Sun:
        return "Sun";
    case EncoderRole::Gear1:
        return "Gear1";
    case EncoderRole::Gear2:
        return "Gear2";
    case EncoderRole::Gear3:
        return "Gear3";
    default:
        return "?";
    }
}

inline const char* RoleKey(EncoderRole role)
{
    switch (role)
    {
    case EncoderRole::Sun:
        return "sun";
    case EncoderRole::Gear1:
        return "g1";
    case EncoderRole::Gear2:
        return "g2";
    case EncoderRole::Gear3:
        return "g3";
    default:
        return "";
    }
}

inline bool ParseRole(const char* text, EncoderRole& role)
{
    if (std::strcmp(text, "sun") == 0)
    {
        role = EncoderRole::Sun;
        return true;
    }
    if (std::strcmp(text, "g1") == 0 || std::strcmp(text, "gear1") == 0)
    {
        role = EncoderRole::Gear1;
        return true;
    }
    if (std::strcmp(text, "g2") == 0 || std::strcmp(text, "gear2") == 0)
    {
        role = EncoderRole::Gear2;
        return true;
    }
    if (std::strcmp(text, "g3") == 0 || std::strcmp(text, "gear3") == 0)
    {
        role = EncoderRole::Gear3;
        return true;
    }
    return false;
}

inline const char* CauseName(uint8_t cause)
{
    switch (cause)
    {
    case PositionRegister::CauseOk:
        return "ok";
    case PositionRegister::CauseMagnetic:
        return "magnetic";
    case PositionRegister::CauseNoFrame:
        return "no-frame";
    default:
        return "?";
    }
}

inline uint16_t ReadLe16(const uint8_t* bytes, unsigned index)
{
    return static_cast<uint16_t>(bytes[index] |
                                 (static_cast<uint16_t>(bytes[index + 1u])
                                  << 8u));
}

inline uint32_t ReadLe32(const uint8_t* bytes, unsigned index)
{
    return static_cast<uint32_t>(bytes[index]) |
           (static_cast<uint32_t>(bytes[index + 1u]) << 8u) |
           (static_cast<uint32_t>(bytes[index + 2u]) << 16u) |
           (static_cast<uint32_t>(bytes[index + 3u]) << 24u);
}

#endif /* SIM_SIM_UTIL_H */
