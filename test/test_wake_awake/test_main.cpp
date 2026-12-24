// Layer 2: commands, the board held awake, low battery, the OTA windows

#include "testing/fake_hal.h"

using pool::testing::World;

void setUp() {}
void tearDown() {}

#define WITHIN(lo, hi, actual)                                             \
    TEST_ASSERT_TRUE_MESSAGE((actual) >= (lo) && (actual) <= (hi),         \
                             (std::string(#actual " = ") + std::to_string(actual)).c_str())

static const char STATE[] = "pool-thermometer/state";
static const char LIGHT_SET[] = "pool-thermometer/light/set";
static const char LIGHT_STATE[] = "pool-thermometer/light/state";
static const char SLEEP_SET[] = "pool-thermometer/sleep_mode/set";
static const char SLEEP_STATE[] = "pool-thermometer/sleep_mode/state";

// Held awake by the user for one second
static void hold(World &w)
{
    w.settle();
    w.broker.setRetained(SLEEP_SET, "OFF");
    w.boot();
    TEST_ASSERT_FALSE(w.run(1000));
}

void test_retained_light_on_switches_on_and_stays_awake()
{
    World w;
    w.settle();
    w.broker.setRetained(LIGHT_SET, "ON");
    w.boot();
    TEST_ASSERT_FALSE(w.run(5000));
    TEST_ASSERT_TRUE(w.hal.lightOn && w.hal.otaBegun && w.hal.bmeNormal);
    TEST_ASSERT_EQUAL_STRING("ON", w.retained(LIGHT_STATE).c_str());
    TEST_ASSERT_EQUAL_STRING("OFF", w.retained(SLEEP_STATE).c_str());
    TEST_ASSERT_EQUAL_STRING("ON", w.retained(LIGHT_SET).c_str()); // never cleared by the device
}

void test_ota_is_not_started_on_a_normal_wake()
{
    World w;
    w.settle();
    TEST_ASSERT_TRUE(w.wake());
    TEST_ASSERT_FALSE(w.hal.otaBegun);
    TEST_ASSERT_EQUAL_INT(0, w.hal.otaHandles);
}

void test_awake_mode_publishes_state_every_10_s()
{
    World w;
    w.settle();
    w.broker.setRetained(SLEEP_SET, "OFF");
    w.boot();
    TEST_ASSERT_FALSE(w.run(35000));
    TEST_ASSERT_EQUAL_INT(4, w.count(STATE));
}

void test_sleep_on_while_light_on_is_refused_and_state_republished()
{
    World w;
    w.settle();
    w.broker.setRetained(LIGHT_SET, "ON");
    w.boot();
    w.run(1000);
    const int before = w.count(SLEEP_STATE);
    w.send(SLEEP_SET, "ON");
    TEST_ASSERT_FALSE(w.run(5000));
    TEST_ASSERT_EQUAL_INT(before + 1, w.count(SLEEP_STATE));
    TEST_ASSERT_EQUAL_STRING("OFF", w.retained(SLEEP_STATE).c_str());
}

void test_light_off_restores_sleep_2_s_later()
{
    World w;
    w.settle();
    w.broker.setRetained(LIGHT_SET, "ON");
    w.boot();
    w.run(5000);
    const uint32_t at = w.clock.ms;
    w.send(LIGHT_SET, "OFF");
    TEST_ASSERT_TRUE(w.run());
    WITHIN(at + 2000, at + 2100, w.hal.sleepAtMs);
    TEST_ASSERT_FALSE(w.hal.lightOn);
    TEST_ASSERT_EQUAL_STRING("OFF", w.retained(LIGHT_STATE).c_str());
    TEST_ASSERT_EQUAL_STRING("ON", w.retained(SLEEP_STATE).c_str());
}

void test_sleep_on_sleeps_at_once()
{
    World w;
    hold(w);
    const uint32_t at = w.clock.ms;
    w.send(SLEEP_SET, "ON");
    TEST_ASSERT_TRUE(w.run());
    WITHIN(at, at + 50, w.hal.sleepAtMs);
    TEST_ASSERT_EQUAL_STRING("ON", w.retained(SLEEP_STATE).c_str());
}

void test_every_command_while_awake_is_answered()
{
    World w;
    hold(w);
    const int before = w.count(SLEEP_STATE);
    w.send(SLEEP_SET, "OFF"); // changes nothing
    w.run(10);
    TEST_ASSERT_EQUAL_INT(before + 1, w.count(SLEEP_STATE));
}

void test_invalid_payloads_are_rejected_and_state_republished()
{
    static const char *const invalid[] = {"1", "0", "on", ""};
    World w;
    hold(w);
    for (const char *payload : invalid)
    {
        const int before = w.count(LIGHT_STATE);
        w.broker.publishFrom(LIGHT_SET, payload);
        w.run(10);
        TEST_ASSERT_EQUAL_INT_MESSAGE(before + 1, w.count(LIGHT_STATE), payload);
        TEST_ASSERT_EQUAL_STRING("OFF", w.lastOf(LIGHT_STATE).c_str());
        TEST_ASSERT_FALSE(w.hal.lightOn);
    }
    w.broker.publishFrom(LIGHT_SET, std::string(40, 'O'));
    TEST_ASSERT_FALSE(w.run(100));
    TEST_ASSERT_FALSE(w.hal.lightOn);
}

void test_command_burst_does_not_overflow()
{
    World w;
    hold(w);
    for (const char *payload : {"ON", "OFF", "ON", "OFF", "ON"})
        w.broker.publishFrom(LIGHT_SET, payload);
    TEST_ASSERT_FALSE(w.run(100));
    TEST_ASSERT_TRUE(w.hal.lightOn);
}

void test_low_battery_overwrites_retained_commands_and_sleeps()
{
    World w;
    w.settle();
    w.hal.vccMv = 3400;
    w.broker.setRetained(LIGHT_SET, "ON");
    w.broker.setRetained(SLEEP_SET, "OFF");
    TEST_ASSERT_TRUE(w.wake());
    TEST_ASSERT_EQUAL_STRING("OFF", w.retained(LIGHT_SET).c_str());
    TEST_ASSERT_EQUAL_STRING("ON", w.retained(SLEEP_SET).c_str());
    TEST_ASSERT_EQUAL_STRING("OFF", w.retained(LIGHT_STATE).c_str());
    TEST_ASSERT_EQUAL_STRING("ON", w.retained(SLEEP_STATE).c_str());
    TEST_ASSERT_FALSE(w.hal.lightOn);
    WITHIN(1600u, 1750u, w.hal.sleepAtMs);
    TEST_ASSERT_TRUE(w.wake());
    WITHIN(1600u, 1700u, w.hal.sleepAtMs);
}

void test_low_battery_is_a_no_op_in_the_normal_cycle()
{
    World w;
    w.hal.vccMv = 3400;
    w.settle();
    TEST_ASSERT_TRUE(w.wake());
    TEST_ASSERT_EQUAL_UINT(2, w.broker.log.size());
}

void test_low_battery_ends_the_awake_mode_without_the_broker()
{
    World w;
    hold(w);
    w.broker.up = false;
    w.broker.restart(true);
    w.hal.vccMv = 3400;
    TEST_ASSERT_TRUE(w.run(15000));
}

void test_reconnect_backoff_then_sleep_after_120_s_without_broker()
{
    World w;
    hold(w);
    w.broker.up = false;
    w.broker.restart(true);
    w.s->mqtt.connectBlocksMs = 2000;
    w.s->mqtt.connectTimes.clear();
    const uint32_t lost = w.clock.ms;
    TEST_ASSERT_TRUE(w.run());
    const uint32_t expected[] = {5000, 17000, 39000, 81000};
    TEST_ASSERT_EQUAL_UINT(4, w.s->mqtt.connectTimes.size());
    for (int i = 0; i < 4; i++)
        TEST_ASSERT_UINT32_WITHIN(900, expected[i], w.s->mqtt.connectTimes[i] - lost);
    WITHIN(lost + 120000, lost + 123000, w.hal.sleepAtMs);
    TEST_ASSERT_EQUAL_UINT8(0, w.data().wifi_channel);
}

void test_wifi_loss_while_awake_sleeps_after_120_s()
{
    World w;
    hold(w);
    w.s->mqtt.linkDown = true;
    w.hal.wifiIsUp = false;
    const uint32_t lost = w.clock.ms;
    TEST_ASSERT_TRUE(w.run());
    TEST_ASSERT_EQUAL_INT(1, w.s->mqtt.connectAttempts); // none without WiFi
    WITHIN(lost + 120000, lost + 121000, w.hal.sleepAtMs);
}

void test_reconnect_republishes_control_states_but_not_discovery()
{
    World w;
    hold(w);
    w.broker.restart(true);
    w.broker.clearLog();
    TEST_ASSERT_FALSE(w.run(9000));
    TEST_ASSERT_EQUAL_INT(2, w.s->mqtt.connectAttempts);
    TEST_ASSERT_TRUE(w.broker.has(LIGHT_STATE, "OFF"));
    TEST_ASSERT_TRUE(w.broker.has(SLEEP_STATE, "OFF"));
    TEST_ASSERT_EQUAL_INT(0, w.count("homeassistant/device/pool_thermometer/config"));
}

void test_cached_lease_expiry_turns_dhcp_on_while_awake()
{
    World w;
    w.hal.lease.renew_s = 240;
    hold(w); // 60 s + 60 s + two wakes are used
    TEST_ASSERT_TRUE(w.hal.lastBeginCached);
    w.run(30000);
    TEST_ASSERT_FALSE(w.hal.dhcpOn);
    w.run(60000);
    TEST_ASSERT_TRUE(w.hal.dhcpOn);
}

// ---------------------------------------------------------------- OTA windows

void test_rescue_window_after_power_on()
{
    World w;
    TEST_ASSERT_TRUE(w.wake(false));
    TEST_ASSERT_TRUE(w.hal.otaBegun);
    WITHIN(60000u, 60100u, w.hal.sleepAtMs);
    TEST_ASSERT_EQUAL_STRING("ON", w.retained(SLEEP_STATE).c_str());
    TEST_ASSERT_EQUAL_UINT32(60, w.hal.sleptSeconds);
}

void test_retained_sleep_on_does_not_close_the_rescue_window()
{
    World w;
    w.broker.setRetained(SLEEP_SET, "ON");
    TEST_ASSERT_TRUE(w.wake(false));
    WITHIN(60000u, 60100u, w.hal.sleepAtMs);
}

void test_rescue_window_when_the_broker_is_down()
{
    World w;
    w.broker.up = false;
    w.connectBlocksMs = 2000;
    TEST_ASSERT_TRUE(w.wake(false));
    TEST_ASSERT_TRUE(w.hal.otaBegun);
    WITHIN(60000u, 62100u, w.hal.sleepAtMs);
    TEST_ASSERT_EQUAL_UINT8(1, w.data().fail_streak);
}

void test_rescue_window_waits_for_wifi()
{
    World w;
    w.hal.scanJoinMs = 9999;
    TEST_ASSERT_TRUE(w.wake(false));
    TEST_ASSERT_FALSE(w.hal.otaBegun);
    w.hal.scanJoinMs = 4200;
    TEST_ASSERT_TRUE(w.wake());
    TEST_ASSERT_TRUE(w.hal.otaBegun);
    TEST_ASSERT_TRUE(w.wake());
    TEST_ASSERT_FALSE(w.hal.otaBegun);
}

// Also a panic, which restarts with the reason "software"
void test_no_rescue_window_and_no_short_sleep_after_a_crash()
{
    for (const char *reason : {"watchdog", "exception", "software", "unknown"})
    {
        World w;
        w.hal.vccMv = 3600; // 600 s tier
        w.settle();
        w.boot(); // crashes here
        w.hal.reason = reason;
        TEST_ASSERT_TRUE(w.wake(false));
        TEST_ASSERT_FALSE_MESSAGE(w.hal.otaBegun, reason);
        TEST_ASSERT_EQUAL_UINT32(600, w.hal.sleptSeconds);
        WITHIN(5000u, 6000u, w.hal.sleepAtMs);
    }
}

void test_rescue_window_after_an_update()
{
    World w;
    hold(w);
    w.hal.otaStart();
    w.hal.otaEnd(true);
    w.broker.setRetained(SLEEP_SET, "ON");
    w.hal.reason = "software";
    TEST_ASSERT_TRUE(w.wake(false));
    TEST_ASSERT_TRUE(w.hal.otaBegun);
    WITHIN(60000u, 60100u, w.hal.sleepAtMs);
}

void test_first_flash_over_1_3_0_opens_the_window()
{
    World w; // the guard range holds garbage, the restart reason is "software"
    w.hal.reason = "software";
    TEST_ASSERT_TRUE(w.wake(false));
    TEST_ASSERT_TRUE(w.hal.otaBegun);
}

void test_no_rescue_window_below_cutoff()
{
    World w;
    w.hal.vccMv = 3400;
    TEST_ASSERT_TRUE(w.wake(false));
    TEST_ASSERT_FALSE(w.hal.otaBegun);
    w.hal.vccMv = 3900; // charged later: the window is not owed any more
    TEST_ASSERT_TRUE(w.wake());
    TEST_ASSERT_FALSE(w.hal.otaBegun);
}

// A new firmware with a wrong broker password must stay reachable
void test_ota_window_when_the_broker_refuses_for_long()
{
    World w;
    w.settle();
    w.broker.up = false;
    int windows = 0;
    for (int i = 1; i <= BROKERLESS_WINDOW_FIRST + BROKERLESS_WINDOW_EVERY; i++)
    {
        TEST_ASSERT_TRUE(w.wake());
        const bool expected = i == BROKERLESS_WINDOW_FIRST || i == BROKERLESS_WINDOW_FIRST + BROKERLESS_WINDOW_EVERY;
        TEST_ASSERT_EQUAL_MESSAGE(expected, w.hal.otaBegun, std::to_string(i).c_str());
        windows += w.hal.otaBegun;
    }
    TEST_ASSERT_EQUAL_INT(2, windows);
    w.broker.up = true;
    TEST_ASSERT_TRUE(w.wake());
    TEST_ASSERT_EQUAL_UINT8(0, w.data().brokerless_wakes);
}

void test_ota_start_switches_the_light_off_and_a_failed_one_restores_it()
{
    World w;
    w.settle();
    w.broker.setRetained(LIGHT_SET, "ON");
    w.boot();
    w.run(1000);
    w.hal.otaStart();
    TEST_ASSERT_FALSE(w.hal.lightOn);
    w.hal.otaEnd(false);
    TEST_ASSERT_TRUE(w.hal.lightOn);
    TEST_ASSERT_FALSE(w.hal.watchdogArmed);
}

// ArduinoOTA waits forever for a sender that disappeared
void test_stalled_upload_ends_in_sleep()
{
    World w;
    hold(w);
    w.hal.otaStart();
    w.hal.wait(OTA_TIMEOUT_MS + 10);
    TEST_ASSERT_TRUE(w.cycle().asleep());
    TEST_ASSERT_TRUE(w.wake() == false); // the next wake is held awake again
}

void test_long_awake_time_counts_as_healthy()
{
    World w;
    hold(w);
    for (int i = 0; i < 2 * CRASH_BOOT_LIMIT; i++)
    {
        w.boot(false); // power is cut or the reset button is used after a minute each time
        w.run(61000);
        TEST_ASSERT_EQUAL_INT(1, w.hal.sensorBegins);
    }
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_retained_light_on_switches_on_and_stays_awake);
    RUN_TEST(test_ota_is_not_started_on_a_normal_wake);
    RUN_TEST(test_awake_mode_publishes_state_every_10_s);
    RUN_TEST(test_sleep_on_while_light_on_is_refused_and_state_republished);
    RUN_TEST(test_light_off_restores_sleep_2_s_later);
    RUN_TEST(test_sleep_on_sleeps_at_once);
    RUN_TEST(test_every_command_while_awake_is_answered);
    RUN_TEST(test_invalid_payloads_are_rejected_and_state_republished);
    RUN_TEST(test_command_burst_does_not_overflow);
    RUN_TEST(test_low_battery_overwrites_retained_commands_and_sleeps);
    RUN_TEST(test_low_battery_is_a_no_op_in_the_normal_cycle);
    RUN_TEST(test_low_battery_ends_the_awake_mode_without_the_broker);
    RUN_TEST(test_reconnect_backoff_then_sleep_after_120_s_without_broker);
    RUN_TEST(test_wifi_loss_while_awake_sleeps_after_120_s);
    RUN_TEST(test_reconnect_republishes_control_states_but_not_discovery);
    RUN_TEST(test_cached_lease_expiry_turns_dhcp_on_while_awake);
    RUN_TEST(test_rescue_window_after_power_on);
    RUN_TEST(test_retained_sleep_on_does_not_close_the_rescue_window);
    RUN_TEST(test_rescue_window_when_the_broker_is_down);
    RUN_TEST(test_rescue_window_waits_for_wifi);
    RUN_TEST(test_no_rescue_window_and_no_short_sleep_after_a_crash);
    RUN_TEST(test_rescue_window_after_an_update);
    RUN_TEST(test_first_flash_over_1_3_0_opens_the_window);
    RUN_TEST(test_no_rescue_window_below_cutoff);
    RUN_TEST(test_ota_window_when_the_broker_refuses_for_long);
    RUN_TEST(test_ota_start_switches_the_light_off_and_a_failed_one_restores_it);
    RUN_TEST(test_stalled_upload_ends_in_sleep);
    RUN_TEST(test_long_awake_time_counts_as_healthy);
    return UNITY_END();
}
