// Layer 2: the broker session of a wake: sentinel, discovery, the state document, falling asleep

#include "testing/fake_hal.h"

using pool::testing::World;

void setUp() {}
void tearDown() {}

#define WITHIN(lo, hi, actual)                                             \
    TEST_ASSERT_TRUE_MESSAGE((actual) >= (lo) && (actual) <= (hi),         \
                             (std::string(#actual " = ") + std::to_string(actual)).c_str())

static const char STATE[] = "pool-thermometer/state";
static const char CONFIG[] = "homeassistant/device/pool_thermometer/config";
static const char SYNC[] = "pool-thermometer/sync/set";

// An ordinary wake follows: 600 s tier, cached WiFi
static void prepare(World &w)
{
    w.hal.vccMv = 3500;
    w.settle();
}

static void lose_echo(World &w)
{
    w.broker.denyPublish = [](const std::string &, const hakit::testing::Message &m) { return m.topic == SYNC; };
}

void test_normal_wake_publishes_exactly_two_messages()
{
    World w;
    prepare(w);
    TEST_ASSERT_TRUE(w.wake());
    TEST_ASSERT_EQUAL_UINT(2, w.broker.log.size());
    TEST_ASSERT_EQUAL_STRING(SYNC, w.broker.log[0].topic.c_str());
    TEST_ASSERT_EQUAL_STRING("1234abcd", w.broker.log[0].payload.c_str());
    TEST_ASSERT_FALSE(w.broker.log[0].retained);
    TEST_ASSERT_EQUAL_STRING(STATE, w.broker.log[1].topic.c_str());
    TEST_ASSERT_FALSE(w.broker.log[1].retained);
    TEST_ASSERT_EQUAL_INT(0, w.broker.violations);
}

void test_login_is_the_slug_and_there_is_no_will()
{
    World w;
    w.boot(false);
    TEST_ASSERT_EQUAL_STRING("pool-thermometer", w.s->mqtt.lastClientId.c_str());
    TEST_ASSERT_EQUAL_STRING("pool-thermometer", w.s->mqtt.lastUser.c_str());
    TEST_ASSERT_EQUAL_STRING("secret", w.s->mqtt.lastPassword.c_str());
    TEST_ASSERT_EQUAL_UINT16(3, w.s->mqtt.socketTimeoutS);
    TEST_ASSERT_EQUAL_UINT(512, w.s->mqtt.bufferSize);
    TEST_ASSERT_NULL(w.broker.willOf(w.s->mqtt.session()));
}

void test_state_document_content()
{
    World w;
    prepare(w);
    const uint32_t previous = w.data().awake_ms;
    TEST_ASSERT_TRUE(w.wake());
    const std::string expected =
        "{\"rssi\":-75,\"restart_reason\":\"deep_sleep\",\"awake_ms\":" + std::to_string(previous) +
        ",\"upper_water_temperature\":12.34,\"bottom_water_temperature\":12.01,\"air_temperature\":10.50,"
        "\"air_humidity\":88.12,\"air_pressure\":1013.25,\"battery\":" +
        std::to_string(pool::soc_from_mv(lroundf(w.data().ocv_ema_mv))) +
        ",\"battery_voltage\":3500,\"battery_voltage_rest\":3500,\"sleep_interval\":600,\"sensor_status\":\"ok\"}";
    TEST_ASSERT_EQUAL_STRING(expected.c_str(), w.lastOf(STATE).c_str());
}

void test_cold_boot_has_no_awake_time()
{
    World w;
    w.boot(false);
    TEST_ASSERT_TRUE(w.lastOf(STATE).find("\"restart_reason\":\"power_on\",\"awake_ms\":null") != std::string::npos);
}

void test_sleeps_on_the_echo_not_after_2_s()
{
    World w;
    prepare(w);
    TEST_ASSERT_TRUE(w.wake());
    WITHIN(1600u, 1700u, w.hal.sleepAtMs);
    WITHIN(1u, 100u, (unsigned)w.data().sentinel_ms);
}

void test_fallback_2_s_when_echo_is_lost()
{
    World w;
    prepare(w);
    lose_echo(w);
    w.broker.setRetained("pool-thermometer/sleep_mode/set", "ON");
    TEST_ASSERT_TRUE(w.wake());
    WITHIN(3630u, 3680u, w.hal.sleepAtMs);
    TEST_ASSERT_EQUAL_HEX16(0xFFFF, w.data().sentinel_ms);
    // A denied echo is not a failed wake: the document was delivered
    TEST_ASSERT_EQUAL_UINT8(0, w.data().fail_streak);

    w.broker.setRetained("pool-thermometer/light/set", "ON");
    w.boot();
    w.run(500);
    TEST_ASSERT_TRUE(w.cycle().control().light_on);
}

// Nothing is read before setup() ends: a slow discovery must not eat the time for the commands
void test_slow_discovery_does_not_lose_the_commands()
{
    World w;
    prepare(w);
    w.broker.setRetained("pool-thermometer/light/set", "OFF");
    w.broker.setRetained("pool-thermometer/sleep_mode/set", "OFF");
    w.payload.replace(w.payload.find("xxx"), 3, "new");
    for (uint32_t ms : {100, 150, 300}) // per 128 bytes of the discovery
    {
        w.payload.replace(w.payload.find("xxx"), 3, std::to_string(ms));
        w.writeBlocksMs = ms;
        w.boot();
        TEST_ASSERT_FALSE(w.run(8000));
        TEST_ASSERT_EQUAL_STRING("OFF", w.retained("pool-thermometer/sleep_mode/state").c_str());
        w.writeBlocksMs = 0;
        w.send("pool-thermometer/sleep_mode/set", "ON");
        TEST_ASSERT_TRUE(w.run());
        w.broker.setRetained("pool-thermometer/sleep_mode/set", "OFF");
    }
}

void test_waiting_data_is_read_after_the_fallback()
{
    World w;
    prepare(w);
    lose_echo(w);
    for (int i = 0; i < 8; i++)
        w.broker.setRetained("pool-thermometer/a" + std::to_string(i) + "/set", "x");
    w.broker.setRetained("pool-thermometer/sleep_mode/set", "OFF");
    w.loopBlocksMs = 300; // the command is read 3 s after the first packet
    w.boot();
    TEST_ASSERT_FALSE(w.run(6000));
    TEST_ASSERT_FALSE(w.cycle().control().sleep_enabled);
}

void test_flooding_broker_cannot_keep_the_board_awake()
{
    for (uint32_t ms : {0, 300})
    {
        World w;
        prepare(w);
        w.flood = true;
        w.loopBlocksMs = ms;
        TEST_ASSERT_TRUE(w.wake());
        WITHIN(6600u, 7000u, w.hal.sleepAtMs); // 5 s after the first look at the socket
    }
}

// A broker that sends single bytes blocks inside the client: the watchdog of the start still runs
void test_half_dead_broker_ends_at_the_watchdog()
{
    World w;
    prepare(w);
    w.flood = true;
    w.loopBlocksMs = 40000;
    w.boot();
    TEST_ASSERT_TRUE(w.hal.watchdogArmed);
    TEST_ASSERT_EQUAL_UINT32(SETUP_TIMEOUT_MS, w.hal.watchdogAt);
    TEST_ASSERT_TRUE(w.run());
}

void test_stale_retained_sentinel_is_ignored()
{
    World w;
    prepare(w);
    w.broker.setRetained("pool-thermometer/a/set", "x"); // foreign, delivered first
    w.broker.setRetained("pool-thermometer/light/set", "ON");
    w.broker.setRetained("pool-thermometer/sleep_mode/set", "OFF");
    w.broker.setRetained(SYNC, "deadbeef");
    TEST_ASSERT_TRUE(w.wake() == false);
    TEST_ASSERT_TRUE(w.cycle().control().light_on);
    TEST_ASSERT_FALSE(w.cycle().control().sleep_enabled);

    World v; // and it doesn't end the wait by itself
    prepare(v);
    lose_echo(v);
    v.broker.setRetained(SYNC, "deadbeef");
    TEST_ASSERT_TRUE(v.wake());
    WITHIN(3630u, 3680u, v.hal.sleepAtMs);
}

void test_no_retained_commands_uses_defaults()
{
    World w;
    prepare(w);
    TEST_ASSERT_TRUE(w.wake());
    TEST_ASSERT_FALSE(w.cycle().control().light_on);
    TEST_ASSERT_TRUE(w.cycle().control().sleep_enabled);
}

void test_old_command_topics_are_ignored()
{
    World w;
    prepare(w);
    w.broker.setRetained("pool-thermometer/set/sleep", "0");
    w.broker.setRetained("pool-thermometer/set/light", "1");
    TEST_ASSERT_TRUE(w.wake());
    TEST_ASSERT_FALSE(w.hal.lightOn);
}

void test_retained_sleep_off_prevents_sleep()
{
    World w;
    prepare(w);
    w.broker.setRetained("pool-thermometer/sleep_mode/set", "OFF");
    w.boot();
    TEST_ASSERT_FALSE(w.run(10000));
    TEST_ASSERT_TRUE(w.hal.otaBegun);
    TEST_ASSERT_FALSE(w.hal.watchdogArmed); // nothing may cut an upload
}

void test_cold_boot_publishes_discovery_before_state()
{
    World w;
    w.boot(false);
    TEST_ASSERT_EQUAL_UINT(3, w.broker.log.size());
    TEST_ASSERT_EQUAL_STRING(SYNC, w.broker.log[0].topic.c_str());
    TEST_ASSERT_EQUAL_STRING(CONFIG, w.broker.log[1].topic.c_str());
    TEST_ASSERT_TRUE(w.broker.log[1].retained);
    TEST_ASSERT_EQUAL_STRING(STATE, w.broker.log[2].topic.c_str());
    std::string expected = w.payload;
    expected.replace(expected.find("############"), 12, "0123456789ab");
    TEST_ASSERT_EQUAL_STRING(expected.c_str(), w.retained(CONFIG).c_str());
}

// Rule 6.10: Home Assistant loses a state that follows the first discovery at once
void test_state_waits_1_s_after_a_published_discovery_only()
{
    World w;
    w.boot(false); // joined at 4240, connected at 4270, discovery takes no time here
    WITHIN(5270u, 5290u, w.clock.ms);
    TEST_ASSERT_EQUAL_INT(1, w.count(STATE));
    w.run();
    w.wake();
    WITHIN(1600u, 1700u, w.hal.sleepAtMs);
}

void test_next_wake_skips_discovery()
{
    World w;
    TEST_ASSERT_TRUE(w.wake(false));
    TEST_ASSERT_TRUE(w.wake());
    TEST_ASSERT_TRUE(w.wake());
    TEST_ASSERT_EQUAL_INT(1, w.count(CONFIG));
}

void test_daily_refresh()
{
    World w;
    w.hal.vccMv = 3500; // 602 s per wake
    TEST_ASSERT_TRUE(w.wake(false));
    TEST_ASSERT_EQUAL_UINT32(60, w.hal.sleptSeconds);
    uint32_t age = 0;
    int wakes = 0;
    while (w.count(CONFIG) == 1)
    {
        age = w.data().discovery_age_s;
        TEST_ASSERT_TRUE(w.wake());
        TEST_ASSERT_EQUAL_UINT32(600, w.hal.sleptSeconds); // also after the refresh
        TEST_ASSERT_TRUE(++wakes < 200);
    }
    WITHIN(86400u, 87002u, age);
    TEST_ASSERT_TRUE(w.data().discovery_age_s < 700);
}

void test_changed_discovery_gives_60_s_once()
{
    World w;
    prepare(w);
    w.payload.replace(w.payload.find("xxx"), 3, "new");
    TEST_ASSERT_TRUE(w.wake());
    TEST_ASSERT_EQUAL_INT(1, w.count(CONFIG));
    TEST_ASSERT_EQUAL_UINT32(60, w.hal.sleptSeconds);
    TEST_ASSERT_TRUE(w.wake());
    TEST_ASSERT_EQUAL_INT(1, w.count(CONFIG));
    TEST_ASSERT_EQUAL_UINT32(600, w.hal.sleptSeconds);
}

void test_failed_discovery_keeps_the_old_config_and_still_delivers_state()
{
    World w;
    prepare(w);
    const uint32_t crc = w.data().discovery_crc;
    w.broker.setRetained(CONFIG, "old");
    w.payload.replace(w.payload.find("xxx"), 3, "new");
    w.failWriteAfterBytes = 300;
    TEST_ASSERT_TRUE(w.wake());
    TEST_ASSERT_EQUAL_INT(1, w.s->sock.stops);
    TEST_ASSERT_EQUAL_STRING("old", w.retained(CONFIG).c_str());
    TEST_ASSERT_EQUAL_INT(2, w.s->mqtt.connectAttempts);
    TEST_ASSERT_EQUAL_INT(1, w.count(STATE));
    TEST_ASSERT_EQUAL_HEX32(crc, w.data().discovery_crc);
    TEST_ASSERT_EQUAL_INT(0, w.broker.violations);
    w.failWriteAfterBytes = -1;
    TEST_ASSERT_TRUE(w.wake());
    TEST_ASSERT_TRUE(w.retained(CONFIG).find("new") != std::string::npos);
}

void test_failed_state_publish_counts_as_a_failed_wake()
{
    World w;
    prepare(w);
    w.boot();
    TEST_ASSERT_TRUE(w.run());
    // The sentinel goes first, so fail the second publish from inside the sensor reading
    World v;
    prepare(v);
    lose_echo(v);
    v.broker.denyPublish = [&v](const std::string &, const hakit::testing::Message &m) {
        if (m.topic == SYNC)
            v.s->mqtt.failPublishes = 1;
        return false;
    };
    TEST_ASSERT_TRUE(v.wake());
    TEST_ASSERT_EQUAL_INT(0, v.count(STATE));
    TEST_ASSERT_EQUAL_UINT8(1, v.data().fail_streak);
    TEST_ASSERT_EQUAL_UINT32(600, v.hal.sleptSeconds);
    TEST_ASSERT_EQUAL_INT(0, v.broker.violations);
    WITHIN(1600u, 1700u, v.hal.sleepAtMs); // the link is gone: no reason to wait for the echo
}

void test_failed_subscribe_is_a_failed_connection()
{
    World w;
    prepare(w);
    w.failSubscribes = 1;
    TEST_ASSERT_TRUE(w.wake());
    TEST_ASSERT_EQUAL_UINT8(1, w.data().fail_streak);
    TEST_ASSERT_EQUAL_UINT(0, w.broker.log.size());
    TEST_ASSERT_EQUAL_INT(0, w.broker.violations);
}

void test_link_lost_before_the_echo_sleeps_at_once()
{
    World w;
    prepare(w);
    lose_echo(w);
    w.boot();
    w.broker.disconnect(w.s->mqtt.session(), false);
    TEST_ASSERT_TRUE(w.run());
    WITHIN(1600u, 1700u, w.hal.sleepAtMs);
    TEST_ASSERT_EQUAL_UINT8(1, w.data().fail_streak);
}

void test_success_clears_the_failure_streak()
{
    World w;
    prepare(w);
    w.broker.up = false;
    for (int i = 0; i < 3; i++)
        w.wake();
    TEST_ASSERT_EQUAL_UINT8(3, w.data().fail_streak);
    w.broker.up = true;
    w.wake();
    TEST_ASSERT_EQUAL_UINT8(0, w.data().fail_streak);
}

void test_sleep_interval_reports_the_coming_sleep()
{
    World w;
    w.hal.vccMv = 3500;
    TEST_ASSERT_TRUE(w.wake(false));
    TEST_ASSERT_TRUE(w.lastOf(STATE).find("\"sleep_interval\":60,") != std::string::npos);
    TEST_ASSERT_TRUE(w.wake());
    TEST_ASSERT_TRUE(w.lastOf(STATE).find("\"sleep_interval\":600,") != std::string::npos);
}

void test_control_states_only_when_changed()
{
    World w;
    TEST_ASSERT_TRUE(w.wake(false)); // unknown: both
    TEST_ASSERT_EQUAL_STRING("OFF", w.retained("pool-thermometer/light/state").c_str());
    TEST_ASSERT_EQUAL_STRING("ON", w.retained("pool-thermometer/sleep_mode/state").c_str());
    TEST_ASSERT_TRUE(w.wake());
    TEST_ASSERT_EQUAL_INT(1, w.count("pool-thermometer/light/state"));
    TEST_ASSERT_EQUAL_INT(1, w.count("pool-thermometer/sleep_mode/state"));
    // A redelivered command that changes nothing is not a new command
    w.broker.setRetained("pool-thermometer/light/set", "OFF");
    w.broker.setRetained("pool-thermometer/sleep_mode/set", "ON");
    TEST_ASSERT_TRUE(w.wake());
    TEST_ASSERT_EQUAL_INT(1, w.count("pool-thermometer/light/state"));
    // With the discovery both go out again
    w.payload.replace(w.payload.find("xxx"), 3, "new");
    TEST_ASSERT_TRUE(w.wake());
    TEST_ASSERT_EQUAL_INT(2, w.count("pool-thermometer/light/state"));
    TEST_ASSERT_EQUAL_INT(2, w.count("pool-thermometer/sleep_mode/state"));
}

void test_clean_disconnect_before_sleep()
{
    World w;
    prepare(w);
    TEST_ASSERT_TRUE(w.wake());
    TEST_ASSERT_EQUAL_INT(-1, w.broker.sessionOf("pool-thermometer"));
    TEST_ASSERT_EQUAL_INT(0, w.s->sock.stops);
    TEST_ASSERT_EQUAL_UINT32(20, w.hal.lastWaitMs);
}

void test_callback_only_queues()
{
    World w;
    prepare(w);
    w.boot();
    const size_t messages = w.broker.log.size();
    w.cycle().onMessage("pool-thermometer/light/set", (const uint8_t *)"ON", 2);
    TEST_ASSERT_FALSE(w.cycle().control().light_on);
    TEST_ASSERT_FALSE(w.hal.lightOn);
    TEST_ASSERT_EQUAL_UINT(messages, w.broker.log.size());
}

void test_debug_topics_only_in_debug_mode()
{
    static const char *const topics[] = {"awake_ms", "wifi_fast", "lease_left_s", "wifi_fails",
                                         "wifi_joined_ms", "wifi_ready_ms", "sentinel_ms", "fail_streak"};
    World w;
    prepare(w);
    w.settings.debug_topics = true;
    const uint32_t previous = w.data().awake_ms;
    TEST_ASSERT_TRUE(w.wake());
    for (const char *t : topics)
        TEST_ASSERT_EQUAL_INT_MESSAGE(1, w.count((std::string("pool-thermometer/debug/") + t).c_str()), t);
    TEST_ASSERT_EQUAL_STRING(std::to_string(previous).c_str(), w.lastOf("pool-thermometer/debug/awake_ms").c_str());
    TEST_ASSERT_EQUAL_STRING("1540", w.lastOf("pool-thermometer/debug/wifi_ready_ms").c_str());
    TEST_ASSERT_EQUAL_STRING("1", w.lastOf("pool-thermometer/debug/wifi_fast").c_str());
}

// Simulated milliseconds: 40 ms per voltage, 20 ms per sensor reading, 30 ms per connect
void test_awake_budget()
{
    World w;
    prepare(w);
    w.wake();
    WITHIN(1500u, 1700u, w.hal.sleepAtMs);
    w.hal.fastJoinMs = 9999; // the scan works
    w.wake();
    WITHIN(8700u, 8900u, w.hal.sleepAtMs);
    w.hal.scanJoinMs = 9999; // no WiFi, first with the cache, then without
    w.wake();
    WITHIN(12500u, 12600u, w.hal.sleepAtMs);
    w.wake();
    WITHIN(8000u, 8200u, w.hal.sleepAtMs); // counted from the end of the sensor start, as in 1.3.0
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_normal_wake_publishes_exactly_two_messages);
    RUN_TEST(test_login_is_the_slug_and_there_is_no_will);
    RUN_TEST(test_state_document_content);
    RUN_TEST(test_cold_boot_has_no_awake_time);
    RUN_TEST(test_sleeps_on_the_echo_not_after_2_s);
    RUN_TEST(test_fallback_2_s_when_echo_is_lost);
    RUN_TEST(test_slow_discovery_does_not_lose_the_commands);
    RUN_TEST(test_waiting_data_is_read_after_the_fallback);
    RUN_TEST(test_flooding_broker_cannot_keep_the_board_awake);
    RUN_TEST(test_half_dead_broker_ends_at_the_watchdog);
    RUN_TEST(test_stale_retained_sentinel_is_ignored);
    RUN_TEST(test_no_retained_commands_uses_defaults);
    RUN_TEST(test_old_command_topics_are_ignored);
    RUN_TEST(test_retained_sleep_off_prevents_sleep);
    RUN_TEST(test_cold_boot_publishes_discovery_before_state);
    RUN_TEST(test_state_waits_1_s_after_a_published_discovery_only);
    RUN_TEST(test_next_wake_skips_discovery);
    RUN_TEST(test_daily_refresh);
    RUN_TEST(test_changed_discovery_gives_60_s_once);
    RUN_TEST(test_failed_discovery_keeps_the_old_config_and_still_delivers_state);
    RUN_TEST(test_failed_state_publish_counts_as_a_failed_wake);
    RUN_TEST(test_failed_subscribe_is_a_failed_connection);
    RUN_TEST(test_link_lost_before_the_echo_sleeps_at_once);
    RUN_TEST(test_success_clears_the_failure_streak);
    RUN_TEST(test_sleep_interval_reports_the_coming_sleep);
    RUN_TEST(test_control_states_only_when_changed);
    RUN_TEST(test_clean_disconnect_before_sleep);
    RUN_TEST(test_callback_only_queues);
    RUN_TEST(test_debug_topics_only_in_debug_mode);
    RUN_TEST(test_awake_budget);
    return UNITY_END();
}
