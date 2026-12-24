#include <string.h>
#include <string>
#include <unity.h>

#include <hakit/testing/golden.h>

#include "ha_discovery.h"

void setUp() {}
void tearDown() {}

static int occurrences(const char *text)
{
    int n = 0;
    for (const char *p = strstr(kDiscoveryPayload, text); p; p = strstr(p + 1, text))
        n++;
    return n;
}

void test_discovery_matches_golden()
{
    TEST_ASSERT_TRUE(hakit::testing::matchesGolden("contract/discovery.json", kDiscoveryPayload,
                                                   sizeof(kDiscoveryPayload) - 1));
}

void test_identity_and_topics()
{
    TEST_ASSERT_EQUAL_STRING("homeassistant/device/pool_thermometer/config", HA_TOPIC_DISCOVERY);
    TEST_ASSERT_EQUAL_STRING("pool-thermometer/state", HA_TOPIC_STATE);
    TEST_ASSERT_EQUAL_STRING("pool-thermometer/light/set", HA_TOPIC_SET(light));
    TEST_ASSERT_EQUAL_STRING("pool-thermometer/light/state", HA_TOPIC_CONTROL_STATE(light));
    TEST_ASSERT_EQUAL_STRING("pool-thermometer/sleep_mode/set", HA_TOPIC_SET(sleep_mode));
    TEST_ASSERT_EQUAL_STRING("pool-thermometer/sleep_mode/state", HA_TOPIC_CONTROL_STATE(sleep_mode));
    TEST_ASSERT_EQUAL_STRING("pool-thermometer/sync/set", HA_TOPIC_SET(sync));
    TEST_ASSERT_EQUAL_STRING("pool-thermometer/+/set", HA_SUB_COMMANDS);
    TEST_ASSERT_EQUAL_INT(1860, HAKIT_EXPIRE_AFTER_S);
}

void test_no_availability_and_retained_optimistic_switches()
{
    TEST_ASSERT_EQUAL_INT(0, occurrences("avty_t"));
    TEST_ASSERT_EQUAL_INT(2, occurrences("\"ret\":true,\"opt\":true"));
    TEST_ASSERT_EQUAL_INT(13, occurrences("\"exp_aft\":1860")); // every sensor
    TEST_ASSERT_EQUAL_INT(15, occurrences("\"uniq_id\":\"pool_thermometer_"));
    TEST_ASSERT_EQUAL_INT(15, occurrences("\"uniq_id\":"));
}

void test_kept_object_ids()
{
    static const char *const kept[] = {
        "sensor.pool_monitor_upper_water_temperature", "sensor.pool_monitor_bottom_water_temperature",
        "sensor.pool_monitor_air_temperature", "sensor.pool_monitor_air_humidity",
        "sensor.pool_monitor_air_pressure", "sensor.pool_monitor_battery_soc",
        "sensor.pool_monitor_battery_voltage", "sensor.pool_monitor_battery_voltage_rest",
        "sensor.pool_monitor_sleep_interval", "sensor.pool_monitor_wi_fi_signal",
        "switch.pool_monitor_light", "switch.pool_monitor_sleep_mode"};
    for (const char *id : kept)
        TEST_ASSERT_EQUAL_INT_MESSAGE(1, occurrences((std::string("\"def_ent_id\":\"") + id + "\"").c_str()), id);
    TEST_ASSERT_EQUAL_INT(12, occurrences("\"def_ent_id\":\"sensor.pool_monitor_") +
                                  occurrences("\"def_ent_id\":\"switch.pool_monitor_"));
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_discovery_matches_golden);
    RUN_TEST(test_identity_and_topics);
    RUN_TEST(test_no_availability_and_retained_optimistic_switches);
    RUN_TEST(test_kept_object_ids);
    return UNITY_END();
}
