// Layer 2: RTC memory, WiFi join, failure backoff and everything that must end in deep sleep

#include "testing/fake_hal.h"

using pool::testing::World;

void setUp() {}
void tearDown() {}

#define WITHIN(lo, hi, actual)                                             \
    TEST_ASSERT_TRUE_MESSAGE((long)(actual) >= (long)(lo) && (long)(actual) <= (long)(hi),         \
                             (std::string(#actual " = ") + std::to_string(actual)).c_str())

static void assert_cold(World &w)
{
    TEST_ASSERT_FALSE(w.hal.lastBeginCached);
    TEST_ASSERT_EQUAL_UINT32(0, w.data().discovery_crc);
    TEST_ASSERT_EQUAL_HEX8(pool::CONTROLS_UNKNOWN, w.data().published_controls);
    TEST_ASSERT_TRUE(isnan(w.data().air_temp_c));
}

void test_rtc_garbage_is_a_cold_boot()
{
    World w;
    w.settle();
    w.rtc.powerLoss();
    w.hal.scanJoinMs = 99999; // stop before the broker changes the data
    w.boot();
    assert_cold(w);
}

void test_rtc_from_1_3_0_is_a_cold_boot()
{
    World w;
    const uint32_t old[17] = {0x504F4F34, 4600, 0x12345678, 7, 0x456D8000, 0x41280000, 0};
    memcpy(w.rtc.raw().data(), old, sizeof old);
    w.hal.scanJoinMs = 99999;
    w.boot();
    assert_cold(w);
    TEST_ASSERT_TRUE(w.cycle().asleep());
    w.hal.scanJoinMs = 4200; // and the new format can be stored over it
    w.wake();
    w.wake();
    TEST_ASSERT_TRUE(w.hal.lastBeginCached);
}

void test_corrupt_rtc_is_a_cold_boot()
{
    World w;
    w.settle();
    w.rtc.raw()[40] ^= 1;
    w.hal.scanJoinMs = 99999;
    w.boot();
    assert_cold(w);
}

void test_rtc_corrupt_on_every_wake_does_not_shorten_the_sleep()
{
    World w;
    w.hal.vccMv = 3500;
    w.settle();
    for (int i = 0; i < 3; i++)
    {
        w.rtc.powerLoss();
        TEST_ASSERT_TRUE(w.wake());
        TEST_ASSERT_EQUAL_UINT32(600, w.hal.sleptSeconds);
        TEST_ASSERT_FALSE(w.hal.otaBegun);
    }
}

void test_hang_on_every_wake_ends_in_the_ota_window()
{
    World w;
    w.settle();
    w.connectBlocksMs = 31000;
    for (int i = 0; i < CRASH_BOOT_LIMIT; i++)
    {
        w.boot();
        TEST_ASSERT_TRUE(w.cycle().asleep());
    }
    TEST_ASSERT_TRUE(w.wake());
    TEST_ASSERT_TRUE(w.hal.otaBegun);
}

void test_valid_rtc_after_another_reset_is_ignored()
{
    World w;
    w.settle();
    w.hal.reason = "external";
    w.hal.scanJoinMs = 99999;
    w.boot(false);
    assert_cold(w);
}

void test_fast_join_uses_the_cached_lease()
{
    World w;
    w.settle();
    TEST_ASSERT_TRUE(w.wake());
    TEST_ASSERT_TRUE(w.hal.lastBeginCached);
    TEST_ASSERT_EQUAL_INT(1, w.hal.wifiBegins);
}

void test_fast_join_failure_falls_back_to_a_scan_in_the_same_wake()
{
    World w;
    w.settle();
    w.hal.fastJoinMs = 9999;
    TEST_ASSERT_TRUE(w.wake());
    TEST_ASSERT_EQUAL_INT(2, w.hal.wifiBegins);
    TEST_ASSERT_EQUAL_UINT8(1, w.data().fast_fails);
    TEST_ASSERT_EQUAL_UINT8(201, w.data().fast_fail_reason);
    TEST_ASSERT_EQUAL_UINT32(40 + 4500 + 4200, w.s->mqtt.connectTimes[0]);
    w.hal.fastJoinMs = 1500;
    TEST_ASSERT_TRUE(w.wake());
    TEST_ASSERT_TRUE(w.hal.lastBeginCached); // the lease was stored again
}

void test_both_joins_fail()
{
    World w;
    w.settle();
    w.hal.fastJoinMs = w.hal.scanJoinMs = 9999;
    TEST_ASSERT_TRUE(w.wake());
    WITHIN(12540u, 12600u, w.hal.sleepAtMs);
    TEST_ASSERT_EQUAL_UINT8(1, w.data().wifi_fails);
    TEST_ASSERT_EQUAL_UINT8(1, w.data().fail_streak);
    TEST_ASSERT_EQUAL_UINT8(0, w.data().wifi_channel);
    TEST_ASSERT_EQUAL_INT(0, w.s->mqtt.connectAttempts);
}

void test_lease_runs_out_across_wakes()
{
    World w;
    w.hal.vccMv = 3500;                      // tier 3, 600 s
    TEST_ASSERT_TRUE(w.wake(false));         // 60 s after the discovery
    const bool cached[] = {true, true, true, false}; // 1800 - ~65 - 60, then 600 s each
    for (bool expected : cached)
    {
        TEST_ASSERT_TRUE(w.wake());
        TEST_ASSERT_EQUAL(expected, w.hal.lastBeginCached);
    }
}

void test_unknown_lease_time_is_never_cached()
{
    World w;
    w.hal.lease.renew_s = 0;
    w.wake(false);
    w.wake();
    TEST_ASSERT_FALSE(w.hal.lastBeginCached);
}

void test_tier_and_ocv_survive_a_sleep()
{
    World w;
    w.hal.vccMv = 3700; // tier 2 with the boot current added back
    w.settle();
    const float ocv = w.data().ocv_ema_mv;
    TEST_ASSERT_EQUAL_UINT8(2, w.data().sleep_tier);
    w.hal.vccMv = 3760; // tier 1 without a history, but not above the hysteresis yet
    TEST_ASSERT_TRUE(w.wake());
    TEST_ASSERT_EQUAL_UINT8(2, w.data().sleep_tier);
    TEST_ASSERT_TRUE(w.data().ocv_ema_mv > ocv && w.data().ocv_ema_mv < 3760);
}

void test_outage_then_recovery()
{
    World w;
    w.settle();
    w.hal.fastJoinMs = w.hal.scanJoinMs = 9999;
    const uint32_t expected[] = {60, 120, 240, 480, 600, 600, 600};
    for (uint32_t s : expected)
    {
        TEST_ASSERT_TRUE(w.wake());
        TEST_ASSERT_EQUAL_UINT32(s, w.hal.sleptSeconds);
    }
    for (int i = 0; i < 250; i++)
        TEST_ASSERT_TRUE(w.wake());
    TEST_ASSERT_EQUAL_UINT8(255, w.data().fail_streak);
    TEST_ASSERT_EQUAL_UINT32(600, w.hal.sleptSeconds);
    w.hal.fastJoinMs = 1500;
    w.hal.scanJoinMs = 4200;
    TEST_ASSERT_TRUE(w.wake());
    TEST_ASSERT_EQUAL_UINT8(0, w.data().fail_streak);
    TEST_ASSERT_EQUAL_UINT32(60, w.hal.sleptSeconds);
}

void test_broker_down_fails_fast_and_drops_the_cache()
{
    World w;
    w.settle();
    w.broker.up = false;
    w.connectBlocksMs = 2000;
    TEST_ASSERT_TRUE(w.wake());
    WITHIN(3500u, 3600u, w.hal.sleepAtMs);
    TEST_ASSERT_EQUAL_UINT(0, w.broker.log.size());
    TEST_ASSERT_EQUAL_UINT8(1, w.data().fail_streak);
    TEST_ASSERT_EQUAL_UINT8(0, w.data().wifi_channel);
    TEST_ASSERT_FALSE(w.hal.otaBegun);
}

void test_light_is_off_before_anything_else()
{
    World w; // FakeHal::wifiBegin() asserts that the light is off and the watchdog runs
    w.wake(false);
    TEST_ASSERT_FALSE(w.hal.lightOn);
}

// ---------------------------------------------------------------- things that hang

void test_hanging_air_sensor_is_skipped_on_the_next_wakes()
{
    World w;
    w.settle();
    w.hal.airHangs = true;
    TEST_ASSERT_TRUE(w.wake());
    WITHIN(5000u, 5100u, w.hal.sleepAtMs);
    TEST_ASSERT_EQUAL_UINT(0, w.broker.log.size());
    // The way back to OTA stays open: the next wakes reach the broker and obey the commands
    for (int i = 0; i < AIR_SKIP_WAKES; i++)
    {
        w.broker.clearLog();
        TEST_ASSERT_TRUE(w.wake());
        TEST_ASSERT_FALSE(w.hal.airStarted);
        TEST_ASSERT_TRUE(w.lastOf("pool-thermometer/state").find("\"sensor_status\":\"air_failed\"") != std::string::npos);
    }
    w.hal.airHangs = false;
    TEST_ASSERT_TRUE(w.wake());
    TEST_ASSERT_TRUE(w.hal.airStarted);
    TEST_ASSERT_TRUE(w.lastOf("pool-thermometer/state").find("\"sensor_status\":\"ok\"") != std::string::npos);
}

void test_setup_watchdog_saves_rtc_and_sleeps()
{
    World w;
    w.settle();
    w.connectBlocksMs = 31000; // e.g. a broker that sends one byte every 3 s
    w.boot();
    w.hal.checkWatchdog();
    TEST_ASSERT_TRUE(w.cycle().asleep());
    TEST_ASSERT_EQUAL_INT(1, w.hal.sleeps);
    w.connectBlocksMs = 30;
    TEST_ASSERT_TRUE(w.wake());
    TEST_ASSERT_TRUE(w.data().ocv_ema_mv > 0);
    TEST_ASSERT_EQUAL_INT(1, w.hal.sleeps);
}

// ---------------------------------------------------------------- crash loop

void test_crash_loop_reaches_ota_and_never_runs_forever()
{
    World w;
    w.settle();
    w.hal.reason = "software"; // how a panic of the ESP8266 core looks
    for (int i = 0; i < CRASH_BOOT_LIMIT; i++)
        w.boot(i == 0); // crashes after setup(): no sleep
    w.broker.clearLog();
    TEST_ASSERT_TRUE(w.wake(false));
    TEST_ASSERT_TRUE(w.hal.otaBegun);
    TEST_ASSERT_TRUE(w.hal.reasonRead); // a crash mark left behind would spoil the next update
    TEST_ASSERT_EQUAL_INT(0, w.hal.sensorBegins);
    TEST_ASSERT_EQUAL_INT(0, w.s->mqtt.connectAttempts);
    WITHIN(60000u, 60100u, w.hal.sleepAtMs);
    TEST_ASSERT_EQUAL_UINT32(600, w.hal.sleptSeconds);
    // The next wake tries again, with nothing left from the RTC memory
    w.boot();
    TEST_ASSERT_FALSE(w.hal.lastBeginCached);
    TEST_ASSERT_EQUAL_INT(1, w.hal.sensorBegins);
    // It crashes again: straight to sleep
    TEST_ASSERT_TRUE(w.wake(false));
    TEST_ASSERT_EQUAL_INT(0, w.hal.wifiBegins);
    WITHIN(0u, 100u, w.hal.sleepAtMs);
    // It works again
    TEST_ASSERT_TRUE(w.wake());
    TEST_ASSERT_EQUAL_INT(1, w.hal.sensorBegins);
    TEST_ASSERT_TRUE(w.wake());
}

void test_safe_boot_without_wifi_or_with_a_low_battery_sleeps()
{
    for (int variant = 0; variant < 2; variant++)
    {
        World w;
        for (int i = 0; i < CRASH_BOOT_LIMIT; i++)
            w.boot(false);
        if (variant == 0)
            w.hal.scanJoinMs = 99999;
        else
            w.hal.vccMv = 3400;
        TEST_ASSERT_TRUE(w.wake(false));
        TEST_ASSERT_FALSE(w.hal.otaBegun);
        WITHIN(0u, 8100u, w.hal.sleepAtMs);
    }
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_rtc_garbage_is_a_cold_boot);
    RUN_TEST(test_rtc_from_1_3_0_is_a_cold_boot);
    RUN_TEST(test_corrupt_rtc_is_a_cold_boot);
    RUN_TEST(test_rtc_corrupt_on_every_wake_does_not_shorten_the_sleep);
    RUN_TEST(test_hang_on_every_wake_ends_in_the_ota_window);
    RUN_TEST(test_valid_rtc_after_another_reset_is_ignored);
    RUN_TEST(test_fast_join_uses_the_cached_lease);
    RUN_TEST(test_fast_join_failure_falls_back_to_a_scan_in_the_same_wake);
    RUN_TEST(test_both_joins_fail);
    RUN_TEST(test_lease_runs_out_across_wakes);
    RUN_TEST(test_unknown_lease_time_is_never_cached);
    RUN_TEST(test_tier_and_ocv_survive_a_sleep);
    RUN_TEST(test_outage_then_recovery);
    RUN_TEST(test_broker_down_fails_fast_and_drops_the_cache);
    RUN_TEST(test_light_is_off_before_anything_else);
    RUN_TEST(test_hanging_air_sensor_is_skipped_on_the_next_wakes);
    RUN_TEST(test_setup_watchdog_saves_rtc_and_sleeps);
    RUN_TEST(test_crash_loop_reaches_ota_and_never_runs_forever);
    RUN_TEST(test_safe_boot_without_wifi_or_with_a_low_battery_sleeps);
    return UNITY_END();
}
