#include <unity.h>

#include <hakit/testing/fake_storage.h>

#include "boot_guard.h"

void setUp() {}
void tearDown() {}

using pool::BootGuard;
using Mode = pool::BootGuard::Mode;

static hakit::testing::FakeRtc *rtc;
static Mode boot()
{
    BootGuard g(*rtc);
    return g.begin();
}
#define MODE(expected, actual) TEST_ASSERT_EQUAL_INT((int)(expected), (int)(actual))

void test_ordinary_wakes_stay_normal()
{
    hakit::testing::FakeRtc r(RTC_GUARD_BYTES);
    rtc = &r;
    for (int i = 0; i < 20; i++)
    {
        BootGuard g(r);
        MODE(Mode::Normal, g.begin());
        g.healthy();
    }
}

void test_crash_loop_ends_in_a_window_then_sleeps()
{
    hakit::testing::FakeRtc r(RTC_GUARD_BYTES);
    rtc = &r;
    for (int i = 0; i < CRASH_BOOT_LIMIT; i++)
        MODE(Mode::Normal, boot());
    int windows = 0;
    // Each round: safe boot, sleep, one normal try that crashes
    for (int i = 0; i < 2 * SAFE_WINDOW_EVERY; i++)
    {
        BootGuard g(r);
        const Mode m = g.begin();
        TEST_ASSERT_TRUE(m != Mode::Normal);
        TEST_ASSERT_EQUAL(i % SAFE_WINDOW_EVERY == 0, m == Mode::SafeWindow);
        windows += m == Mode::SafeWindow;
        g.safeSleep();
        MODE(Mode::Normal, boot());
    }
    TEST_ASSERT_EQUAL_INT(2, windows);
}

void test_crash_inside_the_window_sleeps_at_once()
{
    hakit::testing::FakeRtc r(RTC_GUARD_BYTES);
    rtc = &r;
    for (int i = 0; i < CRASH_BOOT_LIMIT; i++)
        boot();
    MODE(Mode::SafeWindow, boot());
    MODE(Mode::SafeSleep, boot());
}

void test_one_good_wake_ends_safe_mode()
{
    hakit::testing::FakeRtc r(RTC_GUARD_BYTES);
    rtc = &r;
    for (int i = 0; i <= CRASH_BOOT_LIMIT; i++)
        boot();
    BootGuard g(r);
    g.begin();
    g.safeSleep();
    BootGuard h(r);
    MODE(Mode::Normal, h.begin());
    h.healthy();
    for (int i = 0; i < CRASH_BOOT_LIMIT; i++)
        MODE(Mode::Normal, boot());
    MODE(Mode::SafeWindow, boot());
}

void test_planned_restart_is_told_from_a_crash()
{
    hakit::testing::FakeRtc r(RTC_GUARD_BYTES);
    BootGuard first(r);
    first.begin();
    TEST_ASSERT_TRUE(first.restartWasPlanned()); // garbage: power-on or the first flash
    BootGuard crashed(r);
    crashed.begin();
    TEST_ASSERT_FALSE(crashed.restartWasPlanned());
    crashed.planRestart();
    BootGuard updated(r);
    updated.begin();
    TEST_ASSERT_TRUE(updated.restartWasPlanned());
    BootGuard next(r);
    next.begin();
    TEST_ASSERT_FALSE(next.restartWasPlanned());
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_ordinary_wakes_stay_normal);
    RUN_TEST(test_crash_loop_ends_in_a_window_then_sleeps);
    RUN_TEST(test_crash_inside_the_window_sleeps_at_once);
    RUN_TEST(test_one_good_wake_ends_safe_mode);
    RUN_TEST(test_planned_restart_is_told_from_a_crash);
    return UNITY_END();
}
