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
    return UNITY_END();
}
