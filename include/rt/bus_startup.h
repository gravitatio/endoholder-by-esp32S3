#pragma once
#include <cstdint>

namespace rt {
// Keep timeout and a positively observed configuration mismatch distinct.
template<class Bus>
bool busInitializationFault(const Bus& bus,bool ready) {
    return !ready && bus.realtimeConfigMismatch();
}
// Used only before the motion scheduler starts; the USB task runs independently.
template<class Bus, class Clock, class Wait>
bool initializeBusAtBoot(Bus& bus, Clock clock, Wait wait) {
    constexpr uint64_t window_us=2000000;
    const uint64_t started=clock();
    for(;;) {
        // This is the existing read-only check of all four servos. A missing
        // reply is not a permanent configuration fault during power-up.
        if(bus.initRealtime()) return true;
        const uint64_t elapsed=clock()-started;
        if(elapsed>=window_us) return false;
        // Probe time counts toward the window. Only the last bounded probe
        // may finish beyond it; an absent bus cannot stall boot indefinitely.
        const uint64_t remaining_ms=(window_us-elapsed+999)/1000;
        wait(static_cast<uint32_t>(remaining_ms<100?remaining_ms:100));
    }
}
} // namespace rt
