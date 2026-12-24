#include <math.h>
#include <unity.h>

#include "pool_logic.h"

void setUp() {}
void tearDown() {}

// ---------------------------------------------------------------- sensors

void test_ds18b20_rejects_disconnected() { TEST_ASSERT_FALSE(pool::ds18b20_reading_valid(-127.0f)); }
void test_ds18b20_rejects_power_on_value() { TEST_ASSERT_FALSE(pool::ds18b20_reading_valid(85.0f)); }
void test_ds18b20_rejects_nan() { TEST_ASSERT_FALSE(pool::ds18b20_reading_valid(NAN)); }
void test_ds18b20_accepts_near_85() { TEST_ASSERT_TRUE(pool::ds18b20_reading_valid(84.9375f)); }
void test_ds18b20_accepts_normal() { TEST_ASSERT_TRUE(pool::ds18b20_reading_valid(3.81f)); }

void test_ds18b20_accepts_range_edges()
{
    TEST_ASSERT_TRUE(pool::ds18b20_reading_valid(-55.0f));
    TEST_ASSERT_TRUE(pool::ds18b20_reading_valid(125.0f));
}

void test_ds18b20_rejects_out_of_range()
{
    TEST_ASSERT_FALSE(pool::ds18b20_reading_valid(125.5f));
    TEST_ASSERT_FALSE(pool::ds18b20_reading_valid(-60.0f));
}

void test_in_range_rejects_nan() { TEST_ASSERT_FALSE(pool::in_range(NAN, 0.0f, 100.0f)); }

void test_in_range_inclusive()
{
    TEST_ASSERT_TRUE(pool::in_range(100.0f, 0.0f, 100.0f));
    TEST_ASSERT_TRUE(pool::in_range(0.0f, 0.0f, 100.0f));
    TEST_ASSERT_FALSE(pool::in_range(100.1f, 0.0f, 100.0f));
}

// ---------------------------------------------------------------- vcc

void test_vcc_rounds_not_truncates()
{
    const uint16_t a[] = {3300, 3300};
    TEST_ASSERT_EQUAL_INT(3194, pool::vcc_average_mv(a, 2, 0.958f, 32.4f));
}

void test_vcc_averages_before_correction()
{
    const uint16_t b[] = {3000, 3001};
    TEST_ASSERT_EQUAL_INT(2907, pool::vcc_average_mv(b, 2, 0.958f, 32.4f));
}

void test_vcc_empty_is_zero()
{
    const uint16_t a[] = {3300};
    TEST_ASSERT_EQUAL_INT(0, pool::vcc_average_mv(a, 0, 0.958f, 32.4f));
}

// ---------------------------------------------------------------- sleep

void test_sleep_us() { TEST_ASSERT_EQUAL_UINT64(120000000ULL, pool::sleep_duration_us(120)); }
void test_sleep_us_no_overflow() { TEST_ASSERT_EQUAL_UINT64(4000000000ULL, pool::sleep_duration_us(4000)); }

// ---------------------------------------------------------------- commands

using pool::Command;

static bool no_actions(const pool::ControlActions &a)
{
    return !a.light_changed && !a.publish_sleep_state && !a.bme_normal_mode && !a.go_sleep;
}

void test_default_state()
{
    pool::ControlState s;
    TEST_ASSERT_FALSE(s.light_on);
    TEST_ASSERT_TRUE(s.sleep_enabled);
    TEST_ASSERT_FALSE(s.sleep_disabled_by_light);
}

void test_light_on_disables_sleep()
{
    pool::ControlState s;
    auto a = pool::apply_command(s, Command::LightOn);
    TEST_ASSERT_TRUE(s.light_on);
    TEST_ASSERT_FALSE(s.sleep_enabled);
    TEST_ASSERT_TRUE(s.sleep_disabled_by_light);
    TEST_ASSERT_TRUE(a.light_changed && a.publish_sleep_state && a.bme_normal_mode);
    TEST_ASSERT_FALSE(a.go_sleep);
}

void test_light_off_restores_sleep_disabled_by_light()
{
    pool::ControlState s;
    pool::apply_command(s, Command::LightOn);
    auto a = pool::apply_command(s, Command::LightOff);
    TEST_ASSERT_FALSE(s.light_on);
    TEST_ASSERT_TRUE(s.sleep_enabled);
    TEST_ASSERT_FALSE(s.sleep_disabled_by_light);
    TEST_ASSERT_TRUE(a.light_changed && a.publish_sleep_state);
    TEST_ASSERT_FALSE(a.go_sleep);
}

void test_light_off_keeps_sleep_disabled_by_user()
{
    pool::ControlState s;
    pool::apply_command(s, Command::SleepOff);
    pool::apply_command(s, Command::LightOn);
    auto a = pool::apply_command(s, Command::LightOff);
    TEST_ASSERT_FALSE(s.sleep_enabled);
    TEST_ASSERT_TRUE(a.light_changed);
    TEST_ASSERT_FALSE(a.publish_sleep_state);
}

void test_refused_sleep_on_applies_after_light_off()
{
    pool::ControlState s;
    pool::apply_command(s, Command::SleepOff);
    pool::apply_command(s, Command::LightOn);
    pool::apply_command(s, Command::SleepOn);
    auto a = pool::apply_command(s, Command::LightOff);
    TEST_ASSERT_TRUE(s.sleep_enabled);
    TEST_ASSERT_TRUE(a.publish_sleep_state);
}

void test_sleep_on_refused_while_light_on()
{
    pool::ControlState s;
    pool::apply_command(s, Command::LightOn);
    auto a = pool::apply_command(s, Command::SleepOn);
    TEST_ASSERT_FALSE(s.sleep_enabled);
    TEST_ASSERT_TRUE(s.light_on);
    TEST_ASSERT_TRUE(a.publish_sleep_state);
    TEST_ASSERT_FALSE(a.go_sleep);
}

void test_sleep_on_goes_to_sleep()
{
    pool::ControlState s;
    pool::apply_command(s, Command::SleepOff);
    auto a = pool::apply_command(s, Command::SleepOn);
    TEST_ASSERT_TRUE(s.sleep_enabled);
    TEST_ASSERT_TRUE(a.go_sleep);
}

void test_sleep_off_keeps_board_awake()
{
    pool::ControlState s;
    auto a = pool::apply_command(s, Command::SleepOff);
    TEST_ASSERT_FALSE(s.sleep_enabled);
    TEST_ASSERT_FALSE(s.sleep_disabled_by_light);
    TEST_ASSERT_TRUE(a.publish_sleep_state && a.bme_normal_mode);
}

void test_repeated_commands_are_noops()
{
    pool::ControlState s;
    pool::apply_command(s, Command::LightOn);
    TEST_ASSERT_TRUE(no_actions(pool::apply_command(s, Command::LightOn)));
    pool::ControlState t;
    pool::apply_command(t, Command::SleepOff);
    TEST_ASSERT_TRUE(no_actions(pool::apply_command(t, Command::SleepOff)));
    pool::ControlState u;
    TEST_ASSERT_TRUE(no_actions(pool::apply_command(u, Command::SleepOn)));
    TEST_ASSERT_TRUE(no_actions(pool::apply_command(u, Command::LightOff)));
}

static void assert_light_on_user_awake(pool::ControlState &s)
{
    TEST_ASSERT_TRUE(s.light_on);
    TEST_ASSERT_FALSE(s.sleep_enabled);
    TEST_ASSERT_FALSE(s.sleep_disabled_by_light);
    pool::apply_command(s, Command::LightOff);
    TEST_ASSERT_FALSE(s.sleep_enabled);
}

void test_retained_order_light_then_sleep_off()
{
    pool::ControlState s;
    pool::apply_command(s, Command::LightOn);
    pool::apply_command(s, Command::SleepOff);
    assert_light_on_user_awake(s);
}

void test_retained_order_sleep_off_then_light()
{
    pool::ControlState s;
    pool::apply_command(s, Command::SleepOff);
    pool::apply_command(s, Command::LightOn);
    assert_light_on_user_awake(s);
}

void test_retained_order_light_then_sleep_on()
{
    // Retained set/light=1 and set/sleep=1: light wins, sleep resumes after light off
    pool::ControlState s;
    pool::apply_command(s, Command::LightOn);
    pool::apply_command(s, Command::SleepOn);
    TEST_ASSERT_FALSE(s.sleep_enabled);
    pool::apply_command(s, Command::LightOff);
    TEST_ASSERT_TRUE(s.sleep_enabled);
}

// ---------------------------------------------------------------- payloads

static bool parse(const char *str, bool &on)
{
    size_t len = 0;
    while (str[len])
        len++;
    return pool::parse_on_off((const uint8_t *)str, (unsigned int)len, on);
}

void test_parse_on_off_accepts()
{
    bool on = false;
    TEST_ASSERT_TRUE(parse("1", on));
    TEST_ASSERT_TRUE(on);
    TEST_ASSERT_TRUE(parse("0", on));
    TEST_ASSERT_FALSE(on);
}

void test_parse_on_off_rejects_ha_defaults()
{
    bool on = false;
    TEST_ASSERT_FALSE(parse("ON", on));
    TEST_ASSERT_FALSE(parse("OFF", on));
    TEST_ASSERT_FALSE(parse("true", on));
    TEST_ASSERT_FALSE(parse("10", on));
}

void test_parse_on_off_rejects_empty_retained()
{
    bool on = false;
    TEST_ASSERT_FALSE(pool::parse_on_off(nullptr, 0, on));
    TEST_ASSERT_FALSE(parse("", on));
}

// ---------------------------------------------------------------- discovery helpers

void test_crc32_check_value()
{
    const char *str = "123456789";
    TEST_ASSERT_EQUAL_HEX32(0xCBF43926, pool::crc32_final(pool::crc32_update(0xFFFFFFFF, (const uint8_t *)str, 9)));
}

void test_crc32_chunked()
{
    const char *str = "123456789";
    uint32_t c = pool::crc32_update(0xFFFFFFFF, (const uint8_t *)str, 4);
    c = pool::crc32_update(c, (const uint8_t *)str + 4, 5);
    TEST_ASSERT_EQUAL_HEX32(0xCBF43926, pool::crc32_final(c));
}

void test_discovery_needed_skips_same_on_sleep_wake() { TEST_ASSERT_FALSE(pool::discovery_needed(true, true, 0x1234, 0x1234, 5, 100)); }
void test_discovery_needed_on_cold_boot() { TEST_ASSERT_TRUE(pool::discovery_needed(false, true, 0x1234, 0x1234, 5, 100)); }
void test_discovery_needed_rtc_garbage() { TEST_ASSERT_TRUE(pool::discovery_needed(true, false, 0x1234, 0x1234, 5, 100)); }
void test_discovery_needed_on_change() { TEST_ASSERT_TRUE(pool::discovery_needed(true, true, 0x1234, 0x5678, 5, 100)); }
// Broker lost its retained messages or the device was deleted in HA: refresh periodically
void test_discovery_needed_periodic_refresh() { TEST_ASSERT_TRUE(pool::discovery_needed(true, true, 0x1234, 0x1234, 100, 100)); }
void test_discovery_needed_before_refresh() { TEST_ASSERT_FALSE(pool::discovery_needed(true, true, 0x1234, 0x1234, 99, 100)); }

void test_rssi_valid()
{
    TEST_ASSERT_TRUE(pool::rssi_valid(-67));
    TEST_ASSERT_TRUE(pool::rssi_valid(-120));
    TEST_ASSERT_TRUE(pool::rssi_valid(-1));
    TEST_ASSERT_FALSE(pool::rssi_valid(31)); // WiFi.RSSI() error value
    TEST_ASSERT_FALSE(pool::rssi_valid(0));
    TEST_ASSERT_FALSE(pool::rssi_valid(-121));
}

// ---------------------------------------------------------------- battery

void test_soc_table_points()
{
    TEST_ASSERT_EQUAL_INT(100, pool::soc_from_mv(4200));
    TEST_ASSERT_EQUAL_INT(55, pool::soc_from_mv(3850));
    TEST_ASSERT_EQUAL_INT(10, pool::soc_from_mv(3690));
    TEST_ASSERT_EQUAL_INT(0, pool::soc_from_mv(3270));
}

void test_soc_clamps()
{
    TEST_ASSERT_EQUAL_INT(100, pool::soc_from_mv(4350));
    TEST_ASSERT_EQUAL_INT(0, pool::soc_from_mv(3000));
}

void test_soc_interpolates()
{
    // Between 3850 mV (55 %) and 3870 mV (60 %)
    TEST_ASSERT_EQUAL_INT(58, pool::soc_from_mv(3860));
    // Between 3270 mV (0 %) and 3610 mV (5 %)
    TEST_ASSERT_EQUAL_INT(3, pool::soc_from_mv(3474));
}

void test_soc_monotonic()
{
    int prev = pool::soc_from_mv(3000);
    for (int mv = 3001; mv <= 4300; mv++)
    {
        int soc = pool::soc_from_mv(mv);
        TEST_ASSERT_TRUE_MESSAGE(soc >= prev, "SoC must not decrease with voltage");
        prev = soc;
    }
}

void test_ocv_estimate_at_25c()
{
    // 70 mA * 100 mOhm = 7 mV drop at 25 C
    TEST_ASSERT_EQUAL_INT(3707, pool::ocv_estimate_mv(3700, 25.0f, 70, 100, 0.04f));
}

void test_ocv_estimate_cold_doubles_drop()
{
    // At 0 C the resistance is 1 + 0.04 * 25 = 2 times higher
    TEST_ASSERT_EQUAL_INT(3714, pool::ocv_estimate_mv(3700, 0.0f, 70, 100, 0.04f));
}

void test_ocv_estimate_clamps_temperature()
{
    // Below -20 C the correction stops growing: 1 + 0.04 * 45 = 2.8
    TEST_ASSERT_EQUAL_INT(3720, pool::ocv_estimate_mv(3700, -40.0f, 70, 100, 0.04f));
    // Above 45 C it stops shrinking: 1 + 0.04 * (-20) = 0.2
    TEST_ASSERT_EQUAL_INT(3701, pool::ocv_estimate_mv(3700, 60.0f, 70, 100, 0.04f));
}

void test_ocv_estimate_nan_temperature_is_25c()
{
    TEST_ASSERT_EQUAL_INT(3707, pool::ocv_estimate_mv(3700, NAN, 70, 100, 0.04f));
}

void test_ema()
{
    TEST_ASSERT_EQUAL_FLOAT(3725.0f, pool::ema(3700.0f, 3800.0f, 0.25f));
}

// ---------------------------------------------------------------- sleep tiers

void test_tier_for_voltage()
{
    TEST_ASSERT_EQUAL_UINT8(0, pool::sleep_tier_for_mv(3850));
    TEST_ASSERT_EQUAL_UINT8(1, pool::sleep_tier_for_mv(3849));
    TEST_ASSERT_EQUAL_UINT8(1, pool::sleep_tier_for_mv(3750));
    TEST_ASSERT_EQUAL_UINT8(2, pool::sleep_tier_for_mv(3749));
    TEST_ASSERT_EQUAL_UINT8(2, pool::sleep_tier_for_mv(3690));
    TEST_ASSERT_EQUAL_UINT8(3, pool::sleep_tier_for_mv(3689));
}

void test_tier_seconds()
{
    TEST_ASSERT_EQUAL_UINT32(60, pool::sleep_tier_seconds(0));
    TEST_ASSERT_EQUAL_UINT32(120, pool::sleep_tier_seconds(1));
    TEST_ASSERT_EQUAL_UINT32(300, pool::sleep_tier_seconds(2));
    TEST_ASSERT_EQUAL_UINT32(600, pool::sleep_tier_seconds(3));
    TEST_ASSERT_EQUAL_UINT32(600, pool::sleep_tier_seconds(9)); // out of range: longest
}

void test_tier_longer_at_once()
{
    TEST_ASSERT_EQUAL_UINT8(1, pool::next_sleep_tier(0, 3849));
    TEST_ASSERT_EQUAL_UINT8(3, pool::next_sleep_tier(0, 3600)); // several tiers in one step
}

void test_tier_shorter_needs_hysteresis()
{
    TEST_ASSERT_EQUAL_UINT8(3, pool::next_sleep_tier(3, 3700)); // above 3690, below 3690 + 30
    TEST_ASSERT_EQUAL_UINT8(2, pool::next_sleep_tier(3, 3720));
    TEST_ASSERT_EQUAL_UINT8(2, pool::next_sleep_tier(2, 3779));
    TEST_ASSERT_EQUAL_UINT8(1, pool::next_sleep_tier(2, 3780));
    TEST_ASSERT_EQUAL_UINT8(0, pool::next_sleep_tier(3, 3880)); // fully charged battery
}

void test_tier_stays_inside_band()
{
    TEST_ASSERT_EQUAL_UINT8(1, pool::next_sleep_tier(1, 3800));
    TEST_ASSERT_EQUAL_UINT8(1, pool::next_sleep_tier(1, 3870)); // 3850 + 20 is not enough
}

// ---------------------------------------------------------------- low battery

void test_low_battery_light_on_switches_off_and_sleeps()
{
    pool::ControlState s;
    pool::apply_command(s, pool::Command::LightOn);
    const pool::ControlActions a = pool::apply_low_battery(s);
    TEST_ASSERT_TRUE(a.light_changed);
    TEST_ASSERT_TRUE(a.go_sleep);
    TEST_ASSERT_FALSE(s.light_on);
    TEST_ASSERT_TRUE(s.sleep_enabled);
    TEST_ASSERT_FALSE(s.sleep_disabled_by_light);
}

void test_low_battery_overrides_user_sleep_off()
{
    pool::ControlState s;
    pool::apply_command(s, pool::Command::SleepOff);
    const pool::ControlActions a = pool::apply_low_battery(s);
    TEST_ASSERT_FALSE(a.light_changed);
    TEST_ASSERT_TRUE(a.go_sleep);
    TEST_ASSERT_TRUE(s.sleep_enabled);
}

void test_low_battery_is_noop_in_normal_cycle()
{
    pool::ControlState s;
    const pool::ControlActions a = pool::apply_low_battery(s);
    TEST_ASSERT_FALSE(a.light_changed);
    TEST_ASSERT_FALSE(a.go_sleep);
    TEST_ASSERT_TRUE(s.sleep_enabled);
}

// ---------------------------------------------------------------- remaining time

void test_remaining_ms_partial() { TEST_ASSERT_EQUAL_UINT32(550, pool::remaining_ms(1000, 1200, 750)); }

void test_remaining_ms_elapsed()
{
    TEST_ASSERT_EQUAL_UINT32(0, pool::remaining_ms(1000, 1750, 750));
    TEST_ASSERT_EQUAL_UINT32(0, pool::remaining_ms(1000, 5000, 750));
}

void test_remaining_ms_millis_overflow()
{
    TEST_ASSERT_EQUAL_UINT32(650, pool::remaining_ms(0xFFFFFFCEUL, 50, 750)); // 100 ms elapsed
}

// ---------------------------------------------------------------- WiFi cache

void test_wifi_cache_rejects_invalid_rtc() { TEST_ASSERT_FALSE(pool::wifi_cache_usable(false, 6, 3600)); }

void test_wifi_cache_rejects_bad_channel()
{
    TEST_ASSERT_FALSE(pool::wifi_cache_usable(true, 0, 3600)); // 0 = nothing cached
    TEST_ASSERT_FALSE(pool::wifi_cache_usable(true, 14, 3600));
}

void test_wifi_cache_accepts_all_channels()
{
    TEST_ASSERT_TRUE(pool::wifi_cache_usable(true, 1, 3600));
    TEST_ASSERT_TRUE(pool::wifi_cache_usable(true, 13, 1));
}

void test_wifi_cache_rejects_used_up_lease() { TEST_ASSERT_FALSE(pool::wifi_cache_usable(true, 6, 0)); }

void test_lease_left_counts_awake_and_sleep()
{
    TEST_ASSERT_EQUAL_UINT32(3292, pool::lease_left_after_sleep(3600, 7999, 300)); // awake rounded up to 8 s
}

void test_lease_left_stops_at_zero()
{
    TEST_ASSERT_EQUAL_UINT32(0, pool::lease_left_after_sleep(308, 8000, 300));
    TEST_ASSERT_EQUAL_UINT32(0, pool::lease_left_after_sleep(100, 8000, 300));
}

// ---------------------------------------------------------------- failure backoff and bookkeeping

void test_backoff_first_failure_does_not_lengthen()
{
    TEST_ASSERT_EQUAL_UINT32(60, pool::sleep_with_backoff(60, 0, 600));
    TEST_ASSERT_EQUAL_UINT32(60, pool::sleep_with_backoff(60, 1, 600));
}

void test_backoff_sequence()
{
    const uint32_t expected[] = {60, 120, 240, 480, 600, 600};
    for (uint8_t streak = 1; streak <= 6; streak++)
        TEST_ASSERT_EQUAL_UINT32(expected[streak - 1], pool::sleep_with_backoff(60, streak, 600));
}

void test_backoff_saturates_without_overflow()
{
    TEST_ASSERT_EQUAL_UINT32(600, pool::sleep_with_backoff(60, 255, 600));
    TEST_ASSERT_EQUAL_UINT32(600, pool::sleep_with_backoff(600, 255, 600));
}

void test_backoff_from_other_tiers()
{
    TEST_ASSERT_EQUAL_UINT32(240, pool::sleep_with_backoff(120, 2, 600));
    TEST_ASSERT_EQUAL_UINT32(600, pool::sleep_with_backoff(300, 2, 600));
    TEST_ASSERT_EQUAL_UINT32(600, pool::sleep_with_backoff(300, 3, 600));
    TEST_ASSERT_EQUAL_UINT32(600, pool::sleep_with_backoff(600, 2, 600));
}

void test_next_sleep_min_once_wins()
{
    TEST_ASSERT_EQUAL_UINT32(60, pool::next_sleep_seconds(3, 0, true));
    TEST_ASSERT_EQUAL_UINT32(60, pool::next_sleep_seconds(3, 4, true));
}

void test_next_sleep_uses_tier_then_backoff()
{
    TEST_ASSERT_EQUAL_UINT32(60, pool::next_sleep_seconds(0, 0, false));
    TEST_ASSERT_EQUAL_UINT32(600, pool::next_sleep_seconds(3, 0, false));
    TEST_ASSERT_EQUAL_UINT32(240, pool::next_sleep_seconds(0, 3, false));
}

// ESP.deepSleep(0) sleeps forever, and a sleep above 600 s breaks exp_aft
void test_next_sleep_is_always_bounded()
{
    for (int tier = 0; tier < 256; tier++)
        for (int streak = 0; streak < 256; streak++)
        {
            const uint32_t s = pool::next_sleep_seconds((uint8_t)tier, (uint8_t)streak, false);
            TEST_ASSERT_TRUE(s >= 60 && s <= 600);
        }
}

void test_age_after_sleep()
{
    TEST_ASSERT_EQUAL_UINT32(603, pool::age_after_sleep(0, 2710, 600));
    TEST_ASSERT_EQUAL_UINT32(4294967295UL, pool::age_after_sleep(4294967000UL, 5000, 600));
}

void test_rom_from_u64()
{
    const uint8_t expected[8] = {0x28, 0xFF, 0x00, 0x00, 0x00, 0x0A, 0x1B, 0x2C};
    uint8_t rom[8];
    pool::rom_from_u64(0x28FF0000000A1B2CULL, rom);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, rom, 8);
}

void test_control_bits()
{
    pool::ControlState s;
    TEST_ASSERT_EQUAL_HEX8(0x02, pool::control_bits(s));
    pool::apply_command(s, Command::LightOn);
    TEST_ASSERT_EQUAL_HEX8(0x01, pool::control_bits(s));
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_ds18b20_rejects_disconnected);
    RUN_TEST(test_ds18b20_rejects_power_on_value);
    RUN_TEST(test_ds18b20_rejects_nan);
    RUN_TEST(test_ds18b20_accepts_near_85);
    RUN_TEST(test_ds18b20_accepts_normal);
    RUN_TEST(test_ds18b20_accepts_range_edges);
    RUN_TEST(test_ds18b20_rejects_out_of_range);
    RUN_TEST(test_in_range_rejects_nan);
    RUN_TEST(test_in_range_inclusive);
    RUN_TEST(test_vcc_rounds_not_truncates);
    RUN_TEST(test_vcc_averages_before_correction);
    RUN_TEST(test_vcc_empty_is_zero);
    RUN_TEST(test_sleep_us);
    RUN_TEST(test_sleep_us_no_overflow);
    RUN_TEST(test_default_state);
    RUN_TEST(test_light_on_disables_sleep);
    RUN_TEST(test_light_off_restores_sleep_disabled_by_light);
    RUN_TEST(test_light_off_keeps_sleep_disabled_by_user);
    RUN_TEST(test_refused_sleep_on_applies_after_light_off);
    RUN_TEST(test_sleep_on_refused_while_light_on);
    RUN_TEST(test_sleep_on_goes_to_sleep);
    RUN_TEST(test_sleep_off_keeps_board_awake);
    RUN_TEST(test_repeated_commands_are_noops);
    RUN_TEST(test_retained_order_light_then_sleep_off);
    RUN_TEST(test_retained_order_sleep_off_then_light);
    RUN_TEST(test_retained_order_light_then_sleep_on);
    RUN_TEST(test_parse_on_off_accepts);
    RUN_TEST(test_parse_on_off_rejects_ha_defaults);
    RUN_TEST(test_parse_on_off_rejects_empty_retained);
    RUN_TEST(test_crc32_check_value);
    RUN_TEST(test_crc32_chunked);
    RUN_TEST(test_discovery_needed_skips_same_on_sleep_wake);
    RUN_TEST(test_discovery_needed_on_cold_boot);
    RUN_TEST(test_discovery_needed_rtc_garbage);
    RUN_TEST(test_discovery_needed_on_change);
    RUN_TEST(test_discovery_needed_periodic_refresh);
    RUN_TEST(test_discovery_needed_before_refresh);
    RUN_TEST(test_rssi_valid);
    RUN_TEST(test_soc_table_points);
    RUN_TEST(test_soc_clamps);
    RUN_TEST(test_soc_interpolates);
    RUN_TEST(test_soc_monotonic);
    RUN_TEST(test_ocv_estimate_at_25c);
    RUN_TEST(test_ocv_estimate_cold_doubles_drop);
    RUN_TEST(test_ocv_estimate_clamps_temperature);
    RUN_TEST(test_ocv_estimate_nan_temperature_is_25c);
    RUN_TEST(test_ema);
    RUN_TEST(test_tier_for_voltage);
    RUN_TEST(test_tier_seconds);
    RUN_TEST(test_tier_longer_at_once);
    RUN_TEST(test_tier_shorter_needs_hysteresis);
    RUN_TEST(test_tier_stays_inside_band);
    RUN_TEST(test_low_battery_light_on_switches_off_and_sleeps);
    RUN_TEST(test_low_battery_overrides_user_sleep_off);
    RUN_TEST(test_low_battery_is_noop_in_normal_cycle);
    RUN_TEST(test_remaining_ms_partial);
    RUN_TEST(test_remaining_ms_elapsed);
    RUN_TEST(test_remaining_ms_millis_overflow);
    RUN_TEST(test_wifi_cache_rejects_invalid_rtc);
    RUN_TEST(test_wifi_cache_rejects_bad_channel);
    RUN_TEST(test_wifi_cache_accepts_all_channels);
    RUN_TEST(test_wifi_cache_rejects_used_up_lease);
    RUN_TEST(test_lease_left_counts_awake_and_sleep);
    RUN_TEST(test_lease_left_stops_at_zero);
    RUN_TEST(test_backoff_first_failure_does_not_lengthen);
    RUN_TEST(test_backoff_sequence);
    RUN_TEST(test_backoff_saturates_without_overflow);
    RUN_TEST(test_backoff_from_other_tiers);
    RUN_TEST(test_next_sleep_min_once_wins);
    RUN_TEST(test_next_sleep_uses_tier_then_backoff);
    RUN_TEST(test_next_sleep_is_always_bounded);
    RUN_TEST(test_age_after_sleep);
    RUN_TEST(test_rom_from_u64);
    RUN_TEST(test_control_bits);
    return UNITY_END();
}
