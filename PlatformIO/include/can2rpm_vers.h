/*
V1.00 - base file
V1.01 - added error LED for no CAN messages
V1.02 - added WiFi Setup pages
V1.03 - bug: WiFi had 5 s delay on boot; removed for instantaneous start
V1.04 - PlatformIO conversion; native ESP TWAI (replaces ESP32_CAN);
        ESPUI replaced with lightweight API + LittleFS web UI
V1.05 - added Aftermarket ECU support (configurable CAN ID, byte indices, scaling);
        added EEPROM persistence for settings; added self-test mode;
        various bug fixes and optimisations
V1.06 - standardised Forbes Automotive UI theme (shared style.css);
        adopted common wifi_manager (mDNS: can2rpm.local) and ota_manager
        (firmware + filesystem OTA via /api/ota, /api/ota/fs); per-product
        cache-busting on web assets
V1.07 - OTA overhaul (shared ota_manager / wifi_manager v2 + data/ota.js, ported
        from OpenHaldex 9.00): upload callbacks no longer answer mid-body (the
        old per-chunk "200 OK" made the browser drop the connection after the
        first 1.4 kB - a crash in AsyncTCP and a half-written partition, so no
        OTA through the UI had ever completed); filesystem updates unmount
        first, check the announced size, verify the mount and wipe on failure;
        boot only mounts a sane superblock and the web server always starts -
        with no usable UI "/" is a recovery page with the two uploads.
        "Update from GitHub" on the OTA tab (Releases/releases.json via
        tools/make_release.py) plus a Home WiFi (bridge mode) card; power_manager
        holds WiFi up while any browser is active. Assets served no-cache (ETag)
        instead of the hand-bumped ?v=.
        RPM output moved from LEDC to a GPTimer square wave: on Arduino-ESP32
        3.3.x / IDF 5.5.2 the LEDC duty update spins with interrupts off until
        the previous update latches (one timer period on the ESP32), which at
        tach rates trips the 300 ms interrupt watchdog and reboots the board.
        LEDC also pinned the timer to the APB clock, so nothing under ~76 Hz
        was reachable at 10-bit.
V1.08 / V1.09 - (built outside this repo) ESP32-C3 board, per-board OTA, phone
        touch UI. NOTE: the DevKit (ESP32) builds of V1.08 and V1.09 went back to
        the LEDC RPM output on IDF 5.5.x - the combination V1.07 replaced because
        ledc_update_duty() spins with interrupts off at tach rates (hung sweep,
        stuck needle, CAN dropouts). The C3 builds kept the GPTimer output.
V1.10 - DevKit: GPTimer RPM output (V1.07 tree) + V1.09 web UI (touch UI, per-board
        OTA page) and these fixes for 'CAN unhealthy', stuck needle / odd RPM and
        the hanging sweep:
        needle sweep is now a time-based profile run by the RPM task, which is
        the only writer of the output (no more vTaskSuspend of the RPM task, so
        the output can no longer be left on a stale rate); CAN RX / health / RPM
        tasks start before WiFi and before the sweep; sweep aborts once the
        engine turns; TWAI bus-off is recovered and a failed install/start is
        retried; RX queue 5 -> 32 and a blocking RX task at higher priority;
        RPM forced to 0 when its own frame stops (not only when the bus dies);
        wrap-safe frame-age checks (no false 'unhealthy' blips); /api/status
        reports the real output Hz, sweep state and CAN state/error counters,
        and the UI badge says why CAN is unhealthy.

Forbes-Automotive, 2025
*/
#pragma once

#define FW_VERSION "1.10"
