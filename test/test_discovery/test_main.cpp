// Validates the Home Assistant discovery payload against the HA spec
// (docs/superpowers/specs/2026-12-10-ha-discovery.md, sections 3 and 4).
// A typo in a unique_id would create duplicate entities and lose history in HA.

#include <ArduinoJson.h>
#include <stdio.h>
#include <string.h>
#include <unity.h>

#include "ha_discovery.h"

static JsonDocument doc;

void setUp() {}
void tearDown() {}

struct Expected
{
    const char *uniq_id;
    const char *platform;
    const char *entity_id;
    const char *name;
    const char *stat_t;
    const char *dev_cla;   // nullptr = none
    const char *unit;      // nullptr = none
    const char *stat_cla;  // nullptr = none
    int precision;         // -1 = none
    const char *ent_cat;   // nullptr = none
    bool expires;
};

static const Expected EXPECTED[] = {
    {"upper_water_temperature", "sensor", "sensor.pool_monitor_upper_water_temperature", "Upper Water Temperature",
     "/pool-thermometer/ds18b20/upper-water-temp", "temperature", "°C", "measurement", 1, nullptr, true},
    {"bottom_water_temperature", "sensor", "sensor.pool_monitor_bottom_water_temperature", "Bottom Water Temperature",
     "/pool-thermometer/ds18b20/bottom-water-temp", "temperature", "°C", "measurement", 1, nullptr, true},
    {"air_temperature", "sensor", "sensor.pool_monitor_air_temperature", "Air Temperature",
     "/pool-thermometer/bme280/temp", "temperature", "°C", "measurement", 1, nullptr, true},
    {"air_humidity", "sensor", "sensor.pool_monitor_air_humidity", "Air Humidity",
     "/pool-thermometer/bme280/hum", "humidity", "%", "measurement", 0, nullptr, true},
    {"air_pressure", "sensor", "sensor.pool_monitor_air_pressure", "Air Pressure",
     "/pool-thermometer/bme280/press", "atmospheric_pressure", "hPa", "measurement", 0, nullptr, true},
    {"battery_voltage", "sensor", "sensor.pool_monitor_battery_voltage", "Battery Voltage",
     "/pool-thermometer/vcc", "voltage", "mV", "measurement", 0, "diagnostic", true},
    {"pool_monitor_rssi", "sensor", "sensor.pool_monitor_wi_fi_signal", "Wi-Fi Signal",
     "/pool-thermometer/rssi", "signal_strength", "dBm", "measurement", 0, "diagnostic", true},
    {"pool_monitor_sleep_time", "sensor", "sensor.pool_monitor_sleep_interval", "Sleep Interval",
     "/pool-thermometer/sleep_time", "duration", "s", nullptr, 0, "diagnostic", false},
    {"pool_monitor_battery_soc", "sensor", "sensor.pool_monitor_battery_soc", "Battery SoC",
     "/pool-thermometer/soc", "battery", "%", "measurement", 0, nullptr, false},
    {"pool_monitor_battery_voltage_rest", "sensor", "sensor.pool_monitor_battery_voltage_rest", "Battery Rest Voltage",
     "/pool-thermometer/vcc_rest", "voltage", "mV", "measurement", 0, "diagnostic", false},
    {"light", "switch", "switch.pool_monitor_light", "Light",
     "/pool-thermometer/state/light", nullptr, nullptr, nullptr, -1, nullptr, false},
    {"sleep_mode", "switch", "switch.pool_monitor_sleep_mode", "Sleep Mode",
     "/pool-thermometer/state/sleep", nullptr, nullptr, nullptr, -1, "config", false},
};
static const size_t EXPECTED_COUNT = sizeof(EXPECTED) / sizeof(EXPECTED[0]);

static void assert_optional_string(JsonObjectConst c, const char *key, const char *expected, const char *uniq_id)
{
    char msg[96];
    snprintf(msg, sizeof(msg), "%s.%s", uniq_id, key);
    if (expected)
        TEST_ASSERT_EQUAL_STRING_MESSAGE(expected, c[key].as<const char *>(), msg);
    else
        TEST_ASSERT_FALSE_MESSAGE(c[key].is<JsonVariantConst>(), msg);
}

void test_discovery_is_valid_json()
{
    DeserializationError err = deserializeJson(doc, HA_DISCOVERY_PAYLOAD);
    TEST_ASSERT_EQUAL_STRING("Ok", err.c_str());
}

void test_discovery_topic()
{
    TEST_ASSERT_EQUAL_STRING("homeassistant/device/pool_monitor/config", HA_DISCOVERY_TOPIC);
}

void test_discovery_device_block()
{
    JsonObjectConst dev = doc["dev"];
    TEST_ASSERT_EQUAL(1, dev["ids"].size());
    TEST_ASSERT_EQUAL_STRING("pool_monitor", dev["ids"][0].as<const char *>());
    TEST_ASSERT_EQUAL_STRING("Pool Monitor", dev["name"].as<const char *>());
    TEST_ASSERT_EQUAL_STRING("SenMorgan (DIY)", dev["mf"].as<const char *>());
    TEST_ASSERT_EQUAL_STRING("Pool Monitor (2× DS18B20 + BME280)", dev["mdl"].as<const char *>());
    TEST_ASSERT_EQUAL_STRING(FIRMWARE_VERSION, dev["sw"].as<const char *>());
    TEST_ASSERT_EQUAL_STRING("Backyard", dev["sa"].as<const char *>());
    TEST_ASSERT_FALSE(dev["cu"].is<JsonVariantConst>());
    TEST_ASSERT_FALSE(dev["cns"].is<JsonVariantConst>());
    TEST_ASSERT_EQUAL_STRING("pool-thermometer", doc["o"]["name"].as<const char *>());
    TEST_ASSERT_EQUAL_STRING(FIRMWARE_VERSION, doc["o"]["sw"].as<const char *>());
}

void test_discovery_availability()
{
    TEST_ASSERT_EQUAL_STRING("/pool-thermometer/availability", doc["avty_t"].as<const char *>());
    TEST_ASSERT_EQUAL_STRING("online", doc["pl_avail"].as<const char *>());
    TEST_ASSERT_EQUAL_STRING("offline", doc["pl_not_avail"].as<const char *>());
}

void test_discovery_components()
{
    JsonObjectConst cmps = doc["cmps"];
    TEST_ASSERT_EQUAL(EXPECTED_COUNT, cmps.size());
    for (size_t i = 0; i < EXPECTED_COUNT; i++)
    {
        const Expected &e = EXPECTED[i];
        JsonObjectConst c = cmps[e.uniq_id];
        TEST_ASSERT_FALSE_MESSAGE(c.isNull(), e.uniq_id);
        assert_optional_string(c, "p", e.platform, e.uniq_id);
        assert_optional_string(c, "uniq_id", e.uniq_id, e.uniq_id);
        assert_optional_string(c, "default_entity_id", e.entity_id, e.uniq_id);
        assert_optional_string(c, "name", e.name, e.uniq_id);
        assert_optional_string(c, "stat_t", e.stat_t, e.uniq_id);
        assert_optional_string(c, "dev_cla", e.dev_cla, e.uniq_id);
        assert_optional_string(c, "unit_of_meas", e.unit, e.uniq_id);
        assert_optional_string(c, "stat_cla", e.stat_cla, e.uniq_id);
        assert_optional_string(c, "ent_cat", e.ent_cat, e.uniq_id);
        if (e.precision >= 0)
            TEST_ASSERT_EQUAL_INT_MESSAGE(e.precision, c["sug_dsp_prc"].as<int>(), e.uniq_id);
        else
            TEST_ASSERT_FALSE_MESSAGE(c["sug_dsp_prc"].is<JsonVariantConst>(), e.uniq_id);
    }
}

void test_discovery_expire_after()
{
    for (size_t i = 0; i < EXPECTED_COUNT; i++)
    {
        JsonObjectConst c = doc["cmps"][EXPECTED[i].uniq_id];
        if (EXPECTED[i].expires)
            TEST_ASSERT_EQUAL_INT_MESSAGE(AVAILABILITY_TIMEOUT_S, c["exp_aft"].as<int>(), EXPECTED[i].uniq_id);
        else
            TEST_ASSERT_FALSE_MESSAGE(c["exp_aft"].is<JsonVariantConst>(), EXPECTED[i].uniq_id);
    }
}

void test_discovery_expire_after_covers_longest_sleep()
{
    // Three missed wakes at the longest sleep tier before HA marks the sensors unavailable
    TEST_ASSERT_EQUAL_INT(3 * (MAX_SLEEP_TIME_S + AWAKE_TIME_S), AVAILABILITY_TIMEOUT_S);
}

void test_discovery_switches()
{
    const char *ids[] = {"light", "sleep_mode"};
    const char *cmd[] = {"/pool-thermometer/set/light", "/pool-thermometer/set/sleep"};
    for (int i = 0; i < 2; i++)
    {
        JsonObjectConst c = doc["cmps"][ids[i]];
        TEST_ASSERT_EQUAL_STRING(cmd[i], c["cmd_t"].as<const char *>());
        TEST_ASSERT_EQUAL_STRING("1", c["pl_on"].as<const char *>());
        TEST_ASSERT_EQUAL_STRING("0", c["pl_off"].as<const char *>());
        TEST_ASSERT_TRUE(c["ret"].is<bool>() && c["ret"].as<bool>());
        TEST_ASSERT_TRUE(c["opt"].is<bool>() && !c["opt"].as<bool>());
    }
    TEST_ASSERT_EQUAL_STRING("mdi:sleep", doc["cmps"]["sleep_mode"]["ic"].as<const char *>());
}

void test_discovery_bottom_template()
{
    TEST_ASSERT_EQUAL_STRING("{{ (value | float - 0.33) | round(2) if value | is_number else none }}",
                             doc["cmps"]["bottom_water_temperature"]["val_tpl"].as<const char *>());
    for (size_t i = 0; i < EXPECTED_COUNT; i++)
    {
        if (strcmp(EXPECTED[i].uniq_id, "bottom_water_temperature") == 0)
            continue;
        TEST_ASSERT_FALSE_MESSAGE(doc["cmps"][EXPECTED[i].uniq_id]["val_tpl"].is<JsonVariantConst>(), EXPECTED[i].uniq_id);
    }
}

void test_discovery_no_tilde()
{
    // A root-level "~" is not inherited by components in device-based discovery
    TEST_ASSERT_NULL(strstr(HA_DISCOVERY_PAYLOAD, "\"~"));
}

void test_discovery_print()
{
    // For the report: pio test -e native -f test_discovery -v
    printf("\nDiscovery payload: %u bytes\n", (unsigned)(sizeof(HA_DISCOVERY_PAYLOAD) - 1));
    static char pretty[8192];
    serializeJsonPretty(doc, pretty, sizeof(pretty));
    printf("%s\n", pretty);
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_discovery_is_valid_json);
    RUN_TEST(test_discovery_topic);
    RUN_TEST(test_discovery_device_block);
    RUN_TEST(test_discovery_availability);
    RUN_TEST(test_discovery_components);
    RUN_TEST(test_discovery_expire_after);
    RUN_TEST(test_discovery_expire_after_covers_longest_sleep);
    RUN_TEST(test_discovery_switches);
    RUN_TEST(test_discovery_bottom_template);
    RUN_TEST(test_discovery_no_tilde);
    RUN_TEST(test_discovery_print);
    return UNITY_END();
}
