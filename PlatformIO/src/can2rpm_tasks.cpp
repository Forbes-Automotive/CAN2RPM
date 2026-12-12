#include "can2rpm_defs.h"
#include "can2rpm_tasks.h"

static constexpr uint32_t canTimeoutMs = 500;   // no frames at all  -> CAN unhealthy
static constexpr uint32_t rpmTimeoutMs = 500;   // no RPM frame      -> RPM forced to 0

// ─────────────────────────────────────────────────────────────────
// taskCheckError  (every 100 ms, LED blinks at 500 ms)
// CAN health, and zeroes the RPM if its frame stops arriving. Before, a
// stale RPM was only cleared when the WHOLE bus went quiet, so if the RPM
// frame stopped (wrong aftermarket ID, ECU dropping Motor1) while other
// frames kept coming, the needle stayed at the last value indefinitely.
// ─────────────────────────────────────────────────────────────────
static void taskCheckError(void*) {
    uint8_t ledDiv = 0;
    while (1) {
        const uint32_t now = millis();

        const bool busAlive = ageMs(now, lastCAN) <= canTimeoutMs;
        canHealthy = busAlive;
        hasError   = !busAlive;

        if (ageMs(now, lastRpmFrame) > rpmTimeoutMs) {
            vehicleRPM = 0;
            rpmTruth   = false;
        }

        if (++ledDiv >= 5) {
            ledDiv = 0;
            checkError();
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

// ─────────────────────────────────────────────────────────────────
// taskEEP  (every eepRefresh ms)
// Persists current settings to NVS.
// ─────────────────────────────────────────────────────────────────
static void taskEEP(void*) {
    while (1) {
        writeEEP();
        vTaskDelay(pdMS_TO_TICKS(eepRefresh));
    }
}

// ─────────────────────────────────────────────────────────────────
// taskCheckConnections  (every 2 s)
// Drives the WiFi-client-present indicator via checkConnections().
// ─────────────────────────────────────────────────────────────────
static void taskCheckConnections(void*) {
    while (1) {
        checkConnections();
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}

// ─────────────────────────────────────────────────────────────────
// taskUpdateRPM  (every rpmDelay ms)
// The ONLY writer of the RPM output: needle sweep, test mode and live CAN
// RPM are all resolved here, so the output can never be left on a rate
// nobody is commanding any more.
// ─────────────────────────────────────────────────────────────────
static void taskUpdateRPM(void*) {
    while (1) {
        long f = 0;

        if (!needleSweepStep(millis(), f)) {
            if (clusterRPMLimit > 0) {
                const long src = tempDiagTest ? (long)tempRPM : (long)(uint16_t)vehicleRPM;
                f = map(src, 0, (long)clusterRPMLimit, 0, (long)maxRPM);
            } else {
                f = 0;
            }
        }

        frequencyRPM = f < 0 ? 0 : f;
        setFrequencyRPM(frequencyRPM);
        vTaskDelay(pdMS_TO_TICKS(rpmDelay));
    }
}

// CAN receive, health check and RPM output: needed for the gauge, started
// before WiFi so a slow AP / filesystem bring-up never delays them.
void startCoreTasks() {
    startCanReceiveTask();
    xTaskCreate(taskCheckError,       "chkErr", 2048, NULL, 3, NULL);
    xTaskCreate(taskUpdateRPM,        "rpmUpd", 3072, NULL, 5, &updateRPMHandle);
}

// Settings persistence and WiFi housekeeping: started once WiFi is up.
void startServiceTasks() {
    // Give WiFi/Preferences tasks larger stacks to avoid canary trips.
    xTaskCreate(taskEEP,              "eep",    3072, NULL, 2, NULL);
    xTaskCreate(taskCheckConnections, "wifiCk", 4096, NULL, 1, NULL);
}
