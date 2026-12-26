#include <cstdint>
#include <limits>

#include <gtest/gtest.h>

#include "tamr_base/mcu_state.hpp"

namespace {

constexpr std::int64_t kMs = 1'000'000;

TEST(McuClock, StampsKeepTheMcuSpacingWhenArrivalJitters)
{
    tamr_base::McuClock clock;
    bool reset = false;
    std::int64_t last = clock.stamp(1000, 5000 * kMs, reset);
    EXPECT_TRUE(reset);
    EXPECT_EQ(last, 5000 * kMs);
    for (int i = 1; i < 500; ++i) {
        const std::int64_t jitter = (i % 3) * 5 * kMs;
        const auto stamp = clock.stamp(
            1000 + static_cast<std::uint32_t>(i) * 20000, (5000 + i * 20) * kMs + jitter, reset);
        EXPECT_FALSE(reset);
        EXPECT_NEAR(static_cast<double>(stamp - last), 20.0 * kMs, 0.1 * kMs);
        last = stamp;
    }
}

TEST(McuClock, SurvivesWraparound)
{
    tamr_base::McuClock clock;
    bool reset = false;
    clock.stamp(std::numeric_limits<std::uint32_t>::max() - 9999, 0, reset);
    EXPECT_EQ(clock.stamp(10000, 20 * kMs, reset), 20 * kMs);
    EXPECT_FALSE(reset);
}

TEST(McuClock, NoticesARestartedMcu)
{
    tamr_base::McuClock clock;
    bool reset = false;
    clock.stamp(90'000'000, 1000 * kMs, reset);
    EXPECT_EQ(clock.stamp(20000, 3000 * kMs, reset), 3000 * kMs);
    EXPECT_TRUE(reset);
}

TEST(TickCounter, KeepsCountingAcrossWraparoundAndRestart)
{
    tamr_base::TickCounter counter;
    constexpr auto max = std::numeric_limits<std::int32_t>::max();
    const std::int32_t start[2] = {max - 10, 5};
    EXPECT_EQ(counter.update(start, true)[0], 0);
    const std::int32_t wrapped[2] = {std::numeric_limits<std::int32_t>::min() + 9, -5};
    EXPECT_EQ(counter.update(wrapped, false)[0], 20);
    EXPECT_EQ(counter.update(wrapped, false)[1], -10);
    const std::int32_t restarted[2] = {0, 0};
    EXPECT_EQ(counter.update(restarted, true)[0], 20);
    const std::int32_t moved[2] = {7, 0};
    EXPECT_EQ(counter.update(moved, false)[0], 27);
}

}  // namespace
