// Counts of the control cycles whose read() reused the last RTSI state because the
// next package had not fully arrived. Pure and allocation-free, so the realtime
// thread can update it every cycle; unit-tested in test/test_rtsi_reuse_stats.cpp.
//
// The longest run matters more than the total. Each reused cycle hands the
// controllers a joint state one period older, so the tracking gap they compute
// grows by about joint speed x period per cycle in a run: at 100 Hz and 3.6 rad/s,
// a run of 4 adds about 0.14 rad. Scattered single reuses add only one period's
// worth. The hardware interface logs both about every log interval while reuses occur.
#pragma once

#include <algorithm>
#include <cstdint>

namespace ELITE_CS_ROBOT_ROS_DRIVER {

struct RtsiReuseStats {
    // Cycles that reused the last state in the current log window.
    uint64_t reused = 0;
    // Consecutive reused cycles up to now; 0 after a cycle with a fresh package.
    uint64_t run = 0;
    // Longest run seen in the current log window.
    uint64_t longest_run = 0;

    void onReused() {
        ++reused;
        ++run;
        longest_run = std::max(longest_run, run);
    }

    void onFresh() { run = 0; }

    // Start a new log window. A run still in progress carries into it, so its
    // full length is reported when it ends.
    void startWindow() {
        reused = 0;
        longest_run = run;
    }
};

}  // namespace ELITE_CS_ROBOT_ROS_DRIVER
