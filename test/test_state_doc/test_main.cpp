#include <math.h>
#include <string.h>
#include <string>
#include <unity.h>

#include "def.h"
#include "state_doc.h"

#include <hakit/discovery_macros.h>

void setUp() {}
void tearDown() {}

static pool::StateValues normal()
{
    pool::StateValues v;
    v.rssi_dbm = -75;
    v.restart_reason = "deep_sleep";
    v.awake_ms_valid = true;
    v.awake_ms = 2710;
    v.readings = {12.34f, 12.01f, 10.5f, 88.12f, 1013.25f};
    v.battery_percent = 55;
    v.battery_mv = 3820;
    v.battery_rest_mv = 3850;
    v.sleep_interval_s = 600;
    return v;
}

static std::string json(const pool::StateValues &v, bool &ok)
{
    char buffer[STATE_JSON_BYTES];
    hakit::JsonState doc(buffer, sizeof buffer);
    ok = pool::write_state_json(doc, v);
    return doc.c_str();
}

// The same string is the first sample in contract/expected.yaml
void test_document_exact()
{
    bool ok;
    const std::string text = json(normal(), ok);
    TEST_ASSERT_TRUE(ok);
    TEST_ASSERT_EQUAL_STRING(
        "{\"rssi\":-75,\"restart_reason\":\"deep_sleep\",\"awake_ms\":2710,\"upper_water_temperature\":12.34,"
        "\"bottom_water_temperature\":12.01,\"air_temperature\":10.50,\"air_humidity\":88.12,\"air_pressure\":1013.25,"
        "\"battery\":55,\"battery_voltage\":3820,\"battery_voltage_rest\":3850,\"sleep_interval\":600,\"sensor_status\":\"ok\"}",
        text.c_str());
}

// The second sample in contract/expected.yaml
void test_cold_boot_document()
{
    pool::StateValues v = normal();
    v.rssi_dbm = 31; // WiFi.RSSI() error value
    v.restart_reason = "power_on";
    v.awake_ms_valid = false;
    v.readings = {NAN, NAN, NAN, NAN, NAN};
    v.battery_mv = 0;
    v.sleep_interval_s = 60;
    bool ok;
    const std::string text = json(v, ok);
    TEST_ASSERT_TRUE(ok);
    TEST_ASSERT_EQUAL_STRING(
        "{\"rssi\":null,\"restart_reason\":\"power_on\",\"awake_ms\":null,\"upper_water_temperature\":null,"
        "\"bottom_water_temperature\":null,\"air_temperature\":null,\"air_humidity\":null,\"air_pressure\":null,"
        "\"battery\":55,\"battery_voltage\":null,\"battery_voltage_rest\":3850,\"sleep_interval\":60,"
        "\"sensor_status\":\"multiple_failed\"}",
        text.c_str());
}

void test_validated_rejects_ds18b20_sentinels()
{
    pool::RawReadings r = pool::validated({-127.0f, 85.0f, 10, 50, 1000}, 0);
    TEST_ASSERT_TRUE(isnan(r.upper_c));
    TEST_ASSERT_TRUE(isnan(r.bottom_c));
    r = pool::validated({84.9375f, -127.0f, 10, 50, 1000}, -0.33f);
    TEST_ASSERT_EQUAL_FLOAT(84.9375f, r.upper_c);
    TEST_ASSERT_TRUE(isnan(r.bottom_c)); // the offset must not make -127 look different
}

void test_validated_adds_offset_only_to_a_valid_bottom_value()
{
    pool::RawReadings r = pool::validated({12.34f, 12.34f, 10, 50, 1000}, -0.33f);
    TEST_ASSERT_EQUAL_FLOAT(12.34f, r.upper_c);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 12.01f, r.bottom_c);
    TEST_ASSERT_TRUE(isnan(pool::validated({12, NAN, 10, 50, 1000}, -0.33f).bottom_c));
}

void test_validated_air_ranges()
{
    pool::RawReadings r = pool::validated({12, 12, 81, 50, 1000}, 0);
    TEST_ASSERT_TRUE(isnan(r.air_temp_c));
    TEST_ASSERT_EQUAL_FLOAT(50, r.air_humidity);
    r = pool::validated({12, 12, 10, 101, 299}, 0);
    TEST_ASSERT_EQUAL_FLOAT(10, r.air_temp_c);
    TEST_ASSERT_TRUE(isnan(r.air_humidity));
    TEST_ASSERT_TRUE(isnan(r.air_pressure_hpa));
}

void test_sensor_status_tokens()
{
    TEST_ASSERT_EQUAL_STRING("ok", pool::sensor_status(true, true, true));
    TEST_ASSERT_EQUAL_STRING("upper_water_failed", pool::sensor_status(false, true, true));
    TEST_ASSERT_EQUAL_STRING("bottom_water_failed", pool::sensor_status(true, false, true));
    TEST_ASSERT_EQUAL_STRING("air_failed", pool::sensor_status(true, true, false));
    TEST_ASSERT_EQUAL_STRING("multiple_failed", pool::sensor_status(false, true, false));
    TEST_ASSERT_EQUAL_STRING("multiple_failed", pool::sensor_status(false, false, false));
}

void test_every_status_token_is_in_the_ops_macro()
{
    for (int bits = 0; bits < 8; bits++)
    {
        const std::string token = std::string("\"") + pool::sensor_status(bits & 1, bits & 2, bits & 4) + "\"";
        TEST_ASSERT_NOT_NULL_MESSAGE(strstr(POOL_SENSOR_STATUS_OPS, token.c_str()), token.c_str());
    }
}

// One buffered publish: the payload leaves in a single socket write
void test_worst_case_document_fits()
{
    pool::StateValues v = normal();
    v.rssi_dbm = -120;
    v.awake_ms = 4294967295UL;
    v.readings = {-55.0f, -55.33f, -39.99f, 100.0f, 1100.0f};
    v.battery_percent = 100;
    v.battery_mv = v.battery_rest_mv = 65535;
    v.readings.bottom_c = NAN; // the longest status token goes with a null
    bool ok;
    const std::string text = json(v, ok);
    TEST_ASSERT_TRUE(ok);
    TEST_ASSERT_TRUE(text.size() + 7 + strlen(HA_TOPIC_STATE) <= MQTT_BUFFER_BYTES);
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_document_exact);
    RUN_TEST(test_cold_boot_document);
    RUN_TEST(test_validated_rejects_ds18b20_sentinels);
    RUN_TEST(test_validated_adds_offset_only_to_a_valid_bottom_value);
    RUN_TEST(test_validated_air_ranges);
    RUN_TEST(test_sensor_status_tokens);
    RUN_TEST(test_every_status_token_is_in_the_ops_macro);
    RUN_TEST(test_worst_case_document_fits);
    return UNITY_END();
}
