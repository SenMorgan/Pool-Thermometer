/**
 * @file boot_guard.h
 * @brief Ends crash loops: counts boots in a row that didn't end in deep sleep.
 *
 * The restart reason is not used on purpose. It has gaps (a restart by the core can look like an
 * update), and a firmware that hangs until the watchdog puts the board to sleep wakes with an
 * innocent "deep_sleep". The record lives in its own range of the RTC memory. A power loss destroys
 * it, which counts as a fresh start.
 */

#pragma once

#include <string.h>

#include <hakit/persist.h>

#include "rtc_data.h"

namespace pool
{

    class BootGuard
    {
    public:
        enum class Mode : uint8_t
        {
            Normal,
            SafeSleep, // crash loop: sleep at once
            SafeWindow // crash loop: WiFi and OTA only, then sleep
        };

        explicit BootGuard(hakit::Storage &storage) : storage_(storage) {}

        /**
         * @brief Call once, first thing on every boot
         */
        Mode begin()
        {
            memset(&r_, 0, sizeof r_);
            const bool known = hakit::loadBlob(storage_, MAGIC, 1, r_) == hakit::LoadResult::Ok;
            if (!known)
            {
                memset(&r_, 0, sizeof r_);
                hakit::eraseStorage(storage_);
            }
            // Nothing is known after a power-on or the first flash of this firmware
            planned_ = !known || r_.planned;
            if (r_.planned)
                memset(&r_, 0, sizeof r_);

            if (r_.boots < 255)
                r_.boots++;
            Mode mode = Mode::Normal;
            if (r_.boots > CRASH_BOOT_LIMIT)
            {
                // A window that ended in another crash must not be the next loop
                const bool open = r_.safe_boots == 0 && !r_.in_window;
                r_.safe_boots = (r_.safe_boots + 1) % SAFE_WINDOW_EVERY;
                r_.in_window = open;
                mode = open ? Mode::SafeWindow : Mode::SafeSleep;
            }
            save();
            return mode;
        }

        /**
         * @brief A "software" restart of this boot was a finished update, not a crash
         */
        bool restartWasPlanned() const { return planned_; }

        /**
         * @brief The firmware works: it goes to sleep in order, or runs for STABLE_AWAKE_MS
         */
        void healthy()
        {
            memset(&r_, 0, sizeof r_);
            save();
        }

        /**
         * @brief Before the deep sleep of a safe boot: the next wake tries the normal way once
         */
        void safeSleep()
        {
            r_.boots = CRASH_BOOT_LIMIT - 1;
            r_.in_window = 0;
            save();
        }

        /**
         * @brief An update is complete, the restart follows
         */
        void planRestart()
        {
            memset(&r_, 0, sizeof r_);
            r_.planned = 1;
            save();
        }

    private:
        static constexpr uint32_t MAGIC = 0x504F4F47UL; // "POOG"
        struct Record
        {
            uint8_t boots;      // including this one
            uint8_t safe_boots; // modulo SAFE_WINDOW_EVERY
            uint8_t in_window;
            uint8_t planned;
        };

        void save() { hakit::saveBlob(storage_, MAGIC, 1, r_); }

        hakit::Storage &storage_;
        Record r_;
        bool planned_ = false;
    };

} // namespace pool
