/**
 * @file gui_main.cpp
 * @brief Localhost web GUI for the PC simulation: a tiny HTTP server that
 *        drives the modelled shaft through the firmware sample loop and
 *        serves a browser page with the gear train, controls, decoded
 *        position and the I2C register map.
 *
 * Build and run:  cd sim && make gui
 * Then open:      http://127.0.0.1:8080/
 */
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
typedef SOCKET SocketHandle;
#define CLOSE_SOCKET closesocket
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <signal.h>
#include <sys/socket.h>
#include <unistd.h>
typedef int SocketHandle;
#define CLOSE_SOCKET close
#ifndef INVALID_SOCKET
#define INVALID_SOCKET (-1)
#endif
#endif

#include "app_entry.h"
#include "gear_config.h"
#include "gear_train_sim.h"
#include "gui_page.h"
#include "i2c_pos.h"
#include "mt6701.h"
#include "mt6701_slave_sim.h"
#include "sim_control.h"
#include "sim_util.h"

namespace
{
constexpr uint8_t RoleCount = static_cast<uint8_t>(EncoderRole::RoleCount);

/* Fault-injection state mirrored into the fake chips (shared with the console). */
RoleArray<SimControl::FaultState> _faults = {};

const char* ParamValue(const char* query, const char* name)
{
    if (query == nullptr)
    {
        return nullptr;
    }

    const size_t nameLength = std::strlen(name);
    const char*  cursor = query;
    while (*cursor != '\0')
    {
        if (std::strncmp(cursor, name, nameLength) == 0 &&
            cursor[nameLength] == '=')
        {
            return cursor + nameLength + 1u;
        }
        const char* next = std::strchr(cursor, '&');
        if (next == nullptr)
        {
            break;
        }
        cursor = next + 1;
    }
    return nullptr;
}

long ParamLong(const char* query, const char* name, long fallback)
{
    const char* value = ParamValue(query, name);
    return value != nullptr ? std::strtol(value, nullptr, 10) : fallback;
}

void ParamText(const char* query, const char* name, char* out, size_t size)
{
    out[0] = '\0';
    const char* value = ParamValue(query, name);
    if (value == nullptr)
    {
        return;
    }

    size_t index = 0u;
    while (value[index] != '\0' && value[index] != '&' && index + 1u < size)
    {
        out[index] = value[index];
        index++;
    }
    out[index] = '\0';
}

std::string JsonState()
{
    uint8_t bytes[PositionRegister::RegisterCount];
    positionRegister.Select(0u);
    positionRegister.Read(bytes);

    const uint32_t   shaft = Mt6701SlaveSim::ShaftPosition();
    const GearAngles wheelAngles = GearTrainSim::AnglesAt(shaft);
    const uint32_t   count = ReadLe32(bytes, 0u);
    const uint8_t    status = bytes[PositionRegister::RegisterStatus];
    const unsigned   counter =
        ReadLe16(bytes, PositionRegister::RegisterStatus + 1u);

    char        buffer[512];
    std::string json;
    json.reserve(1500u);

    std::snprintf(buffer, sizeof buffer,
                  "{\"config\":{\"inputTeeth\":%u,\"turnRange\":%u,"
                  "\"countsPerTurn\":%u,\"roles\":[",
                  static_cast<unsigned>(GearConfig::InputTeeth),
                  static_cast<unsigned>(GearConfig::TurnRange),
                  static_cast<unsigned>(Mt6701::CountsPerTurn));
    json += buffer;
    for (uint8_t index = 0u; index < RoleCount; index++)
    {
        const EncoderRole role = static_cast<EncoderRole>(index);
        std::snprintf(buffer, sizeof buffer,
                      "%s{\"name\":\"%s\",\"key\":\"%s\",\"teeth\":%u}",
                      index == 0u ? "" : ",", RoleName(role), RoleKey(role),
                      static_cast<unsigned>(GearConfig::TeethForRole(role)));
        json += buffer;
    }
    json += "]},";

    std::snprintf(buffer, sizeof buffer,
                  "\"shaft\":{\"count\":%u,\"turns\":%u,\"angle\":%u},",
                  static_cast<unsigned>(shaft),
                  static_cast<unsigned>(shaft / Mt6701::CountsPerTurn),
                  static_cast<unsigned>(shaft % Mt6701::CountsPerTurn));
    json += buffer;

    json += "\"wheels\":[";
    for (uint8_t index = 0u; index < RoleCount; index++)
    {
        const EncoderRole role = static_cast<EncoderRole>(index);
        std::snprintf(buffer, sizeof buffer, "%s{\"angle\":%u}",
                      index == 0u ? "" : ",",
                      static_cast<unsigned>(wheelAngles[role]));
        json += buffer;
    }
    json += "],";

    json += "\"chips\":[";
    for (uint8_t index = 0u; index < RoleCount; index++)
    {
        const EncoderRole role = static_cast<EncoderRole>(index);
        const unsigned angleRegister =
            PositionRegister::GearAngleRegister(role);
        const unsigned diagRegister =
            PositionRegister::DiagnosticsRegister(role);
        std::snprintf(buffer, sizeof buffer,
                      "%s{\"angle\":%u,\"cause\":%u}",
                      index == 0u ? "" : ",",
                      static_cast<unsigned>(ReadLe16(bytes, angleRegister)),
                      static_cast<unsigned>(bytes[diagRegister]));
        json += buffer;
    }
    json += "],";

    std::snprintf(buffer, sizeof buffer,
                  "\"position\":{\"count\":%u,\"turns\":%u,\"angle\":%u,"
                  "\"status\":%u,\"valid\":%s},",
                  static_cast<unsigned>(count),
                  static_cast<unsigned>(count / Mt6701::CountsPerTurn),
                  static_cast<unsigned>(count % Mt6701::CountsPerTurn),
                  static_cast<unsigned>(status),
                  (status & PositionRegister::StatusValid) != 0u ? "true"
                                                                 : "false");
    json += buffer;

    std::snprintf(buffer, sizeof buffer, "\"counter\":%u,",
                  static_cast<unsigned>(counter));
    json += buffer;

    json += "\"diag\":[";
    for (uint8_t index = 0u; index < RoleCount; index++)
    {
        const EncoderRole role = static_cast<EncoderRole>(index);
        const unsigned diagRegister =
            PositionRegister::DiagnosticsRegister(role);
        std::snprintf(
            buffer, sizeof buffer,
            "%s{\"cause\":%u,\"mg\":%u,\"frameFails\":%u,\"statusFails\":%u,"
            "\"lastFailSeq\":%u}",
            index == 0u ? "" : ",",
            static_cast<unsigned>(bytes[diagRegister]),
            static_cast<unsigned>(bytes[diagRegister + 1u]),
            static_cast<unsigned>(ReadLe16(bytes, diagRegister + 2u)),
            static_cast<unsigned>(ReadLe16(bytes, diagRegister + 4u)),
            static_cast<unsigned>(ReadLe16(bytes, diagRegister + 6u)));
        json += buffer;
    }
    json += "],";

    json += "\"faults\":[";
    for (uint8_t index = 0u; index < RoleCount; index++)
    {
        const EncoderRole role = static_cast<EncoderRole>(index);
        const SimControl::FaultState& fault = _faults[role];
        std::snprintf(buffer, sizeof buffer,
                      "%s{\"track\":%s,\"crc\":%s,\"stuck\":%s,\"field\":%u}",
                      index == 0u ? "" : ",", fault.Track ? "true" : "false",
                      fault.Crc ? "true" : "false",
                      fault.Stuck ? "true" : "false",
                      static_cast<unsigned>(fault.Field));
        json += buffer;
    }
    json += "]}";

    return json;
}

bool HandleApi(const char* path, const char* query, std::string& body)
{
    if (std::strcmp(path, "/api/state") == 0)
    {
        body = JsonState();
        return true;
    }
    if (std::strcmp(path, "/api/sample") == 0)
    {
        AppProcessSample();
        body = JsonState();
        return true;
    }
    if (std::strcmp(path, "/api/reset") == 0)
    {
        SimControl::ClearFaults(_faults);
        AppReset();
        AppProcessSample();
        body = JsonState();
        return true;
    }
    if (std::strcmp(path, "/api/move") == 0)
    {
        const long counts = ParamLong(query, "counts", 0L);
        Mt6701SlaveSim::AdvanceShaft(static_cast<int32_t>(counts));
        AppProcessSample();
        body = JsonState();
        return true;
    }
    if (std::strcmp(path, "/api/set") == 0)
    {
        long turns = ParamLong(query, "turns", 0L);
        long sun = ParamLong(query, "sun", 0L);
        if (turns < 0L)
        {
            turns = 0L;
        }
        if (sun < 0L)
        {
            sun = 0L;
        }
        turns %= static_cast<long>(GearConfig::TurnRange);
        sun %= static_cast<long>(Mt6701::CountsPerTurn);
        Mt6701SlaveSim::SetShaftPosition(
            static_cast<uint32_t>(turns) * Mt6701::CountsPerTurn +
            static_cast<uint32_t>(sun));
        AppProcessSample();
        body = JsonState();
        return true;
    }
    if (std::strcmp(path, "/api/fault") == 0)
    {
        char roleText[16] = {0};
        char kind[16] = {0};
        ParamText(query, "role", roleText, sizeof roleText);
        ParamText(query, "kind", kind, sizeof kind);

        EncoderRole role;
        if (ParseRole(roleText, role))
        {
            SimControl::ApplyFault(_faults, role, kind,
                                   ParamLong(query, "value", 1L));
        }
        AppProcessSample();
        body = JsonState();
        return true;
    }
    return false;
}

void SendAll(SocketHandle client, const std::string& data)
{
    size_t sent = 0u;
    while (sent < data.size())
    {
        const int result =
            send(client, data.data() + sent,
                 static_cast<int>(data.size() - sent), 0);
        if (result <= 0)
        {
            return;
        }
        sent += static_cast<size_t>(result);
    }
}

void SendResponse(SocketHandle client, const char* contentType,
                  const std::string& body)
{
    char header[320];
    const int headerLength = std::snprintf(
        header, sizeof header,
        "HTTP/1.1 200 OK\r\nContent-Type: %s\r\nContent-Length: %u\r\n"
        "Connection: close\r\nCache-Control: no-store\r\n"
        "Access-Control-Allow-Origin: *\r\n\r\n",
        contentType, static_cast<unsigned>(body.size()));
    SendAll(client, std::string(header, static_cast<size_t>(headerLength)));
    SendAll(client, body);
}

void HandleClient(SocketHandle client)
{
    char request[4096];
    const int received = recv(client, request, sizeof(request) - 1, 0);
    if (received <= 0)
    {
        return;
    }
    request[received] = '\0';

    char method[8] = {0};
    char target[2048] = {0};
    if (std::sscanf(request, "%7s %2047s", method, target) != 2)
    {
        return;
    }

    char* query = nullptr;
    char* questionMark = std::strchr(target, '?');
    if (questionMark != nullptr)
    {
        *questionMark = '\0';
        query = questionMark + 1;
    }

    std::string body;
    const char* contentType = "application/json";
    if (std::strcmp(target, "/") == 0 ||
        std::strcmp(target, "/index.html") == 0)
    {
        body = GuiPage::Html;
        contentType = "text/html; charset=utf-8";
    }
    else if (!HandleApi(target, query, body))
    {
        body = "{\"error\":\"not found\"}";
    }

    SendResponse(client, contentType, body);
}
} // namespace

int main(int argc, char** argv)
{
#ifdef _WIN32
    WSADATA wsaData;
    if (WSAStartup(MAKEWORD(2, 2), &wsaData) != 0)
    {
        std::printf("WSAStartup failed\n");
        return 1;
    }
#else
    signal(SIGPIPE, SIG_IGN);
#endif

    int port = 8080;
    if (argc > 1)
    {
        port = std::atoi(argv[1]);
    }

    AppInit();

    const SocketHandle listener = socket(AF_INET, SOCK_STREAM, 0);
    if (listener == INVALID_SOCKET)
    {
        std::printf("socket() failed\n");
        return 1;
    }

    int reuse = 1;
#ifdef _WIN32
    setsockopt(listener, SOL_SOCKET, SO_REUSEADDR,
               reinterpret_cast<const char*>(&reuse), sizeof reuse);
#else
    setsockopt(listener, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof reuse);
#endif

    sockaddr_in address;
    std::memset(&address, 0, sizeof address);
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    address.sin_port = htons(static_cast<unsigned short>(port));

    if (bind(listener, reinterpret_cast<sockaddr*>(&address),
             sizeof address) != 0 ||
        listen(listener, 16) != 0)
    {
        std::printf("bind/listen failed on port %d\n", port);
        return 1;
    }

    std::printf("encoder GUI: http://127.0.0.1:%d/\n", port);
    std::fflush(stdout);

    for (;;)
    {
        const SocketHandle client = accept(listener, nullptr, nullptr);
        if (client == INVALID_SOCKET)
        {
            continue;
        }
        HandleClient(client);
        CLOSE_SOCKET(client);
    }
}
