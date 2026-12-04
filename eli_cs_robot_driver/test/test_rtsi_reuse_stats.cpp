// Unit tests for RtsiReuseStats (rtsi_reuse_stats.hpp): the per-window count of
// control cycles that reused the last RTSI state, and the longest run of them.
#include <gtest/gtest.h>

#include "eli_cs_robot_driver/rtsi_reuse_stats.hpp"

using ELITE_CS_ROBOT_ROS_DRIVER::RtsiReuseStats;

TEST(RtsiReuseStats, StartsEmpty) {
    const RtsiReuseStats s;
    EXPECT_EQ(s.reused, 0u);
    EXPECT_EQ(s.run, 0u);
    EXPECT_EQ(s.longest_run, 0u);
}

TEST(RtsiReuseStats, ScatteredReusesAreRunsOfOne) {
    RtsiReuseStats s;
    for (int i = 0; i < 3; ++i) {
        s.onReused();
        s.onFresh();
    }
    EXPECT_EQ(s.reused, 3u);
    EXPECT_EQ(s.longest_run, 1u);
    EXPECT_EQ(s.run, 0u);
}

TEST(RtsiReuseStats, TheLongestRunIsKeptAfterShorterOnes) {
    RtsiReuseStats s;
    for (int i = 0; i < 4; ++i) s.onReused();
    s.onFresh();
    for (int i = 0; i < 2; ++i) s.onReused();
    s.onFresh();
    EXPECT_EQ(s.reused, 6u);
    EXPECT_EQ(s.longest_run, 4u);
}

TEST(RtsiReuseStats, ANewWindowClearsTheCountAndTheLongestRun) {
    RtsiReuseStats s;
    for (int i = 0; i < 5; ++i) s.onReused();
    s.onFresh();
    s.startWindow();
    EXPECT_EQ(s.reused, 0u);
    EXPECT_EQ(s.longest_run, 0u);
    s.onReused();
    EXPECT_EQ(s.longest_run, 1u);
}

TEST(RtsiReuseStats, ARunInProgressCarriesIntoTheNextWindow) {
    RtsiReuseStats s;
    for (int i = 0; i < 3; ++i) s.onReused();
    s.startWindow();  // the window closes mid-run
    EXPECT_EQ(s.reused, 0u);
    EXPECT_EQ(s.longest_run, 3u);
    for (int i = 0; i < 2; ++i) s.onReused();
    EXPECT_EQ(s.reused, 2u);
    EXPECT_EQ(s.longest_run, 5u);  // the whole run, across the window boundary
}
