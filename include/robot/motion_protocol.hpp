#pragma once
#include <cstdint>
#include <cstdio>
#include <cstring>
namespace motionlog {
inline std::uint32_t crc32(const char* text) {
    std::uint32_t crc = 0xffffffffu;
    for (const unsigned char* p = reinterpret_cast<const unsigned char*>(text); *p; ++p) {
        crc ^= *p;
        for (int i = 0; i < 8; ++i) crc = (crc >> 1) ^ (0xedb88320u & (0u - (crc & 1u)));
    }
    return ~crc;
}
struct ReplayRequest { unsigned run = 0, first = 0, count = 0; bool list = false; };
inline bool parseRequest(const char* line, ReplayRequest& r) {
    if (std::strcmp(line, "MTLIST") == 0) { r = {}; r.list = true; return true; }
    char trailing;
    unsigned run, first, count;
    if (std::sscanf(line, "MTGET %u %u %u %c", &run, &first, &count, &trailing) != 3 ||
        count == 0 || count > 8 || first > 16064 || run == 0) return false;
    r = {run, first, count, false}; return true;
}
}
