#pragma once
#include <stdint.h>

// -DBMCU_AUTO_RECONNECT=1: report AMS version 01.00.06.87 and reconnect to the
// printer between prints. Off by default, the default build is unchanged.
//
// With a real AMS version the printer no longer shows the firmware mismatch
// (HMS 0500-0400-0001-0044, 0500-409D), but it may reject the BMCU with
// 0500-40A3 later on, until it is reconnected. This decides WHEN the BMCU
// reconnects by itself, like unplugging it and plugging it back in.
#ifndef BMCU_AUTO_RECONNECT
#define BMCU_AUTO_RECONNECT 0
#endif

#if BMCU_AUTO_RECONNECT
// Pure logic without hardware access, so it can be tested on a PC.
// All times are milliseconds from a 64-bit clock (no wrap).
namespace reconnect
{

struct Config
{
    uint64_t idle_after_use_ms;   // idle time after the last use before reconnecting
    uint64_t service_silence_ms;  // printer is alive but stopped polling us this long
    uint64_t min_uptime_ms;       // minimum uptime, prevents reset loops
};

struct Input
{
    uint64_t now_ms;
    bool link_ok;       // printer heartbeats are present
    bool registered;    // registered, no AMS numbering in progress
    bool printer_use;   // printer is using a channel or filament is loaded
    bool busy;          // anything is active, including manual loading
    bool safe;          // hardware is in a safe state for a reset
    bool serviced;      // printer polled this unit since the last call
};

struct State
{
    uint64_t last_busy_ms;
    uint64_t last_service_ms;
    bool used;              // printer used filament since boot
    bool was_serviced;      // printer polled this unit since boot
};

inline void reset(State &s, uint64_t now_ms)
{
    s.last_busy_ms = now_ms;
    s.last_service_ms = now_ms;
    s.used = false;
    s.was_serviced = false;
}

// true = reconnect now
inline bool step(State &s, const Config &c, const Input &in)
{
    if (in.serviced)
    {
        s.last_service_ms = in.now_ms;
        s.was_serviced = true;
    }

    if (in.printer_use) s.used = true;
    if (in.busy || in.printer_use)
    {
        s.last_busy_ms = in.now_ms;
        return false;
    }

    // Printer is off or rebooting: do nothing and restart both windows.
    if (!in.link_ok)
    {
        s.last_busy_ms = in.now_ms;
        s.last_service_ms = in.now_ms;
        return false;
    }

    if (!in.registered || !in.safe || in.now_ms < c.min_uptime_ms) return false;

    const bool after_use = s.used &&
        (in.now_ms - s.last_busy_ms) >= c.idle_after_use_ms;
    const bool dropped = s.was_serviced &&
        (in.now_ms - s.last_service_ms) >= c.service_silence_ms &&
        (in.now_ms - s.last_busy_ms) >= c.service_silence_ms;

    return after_use || dropped;
}

}
#endif
