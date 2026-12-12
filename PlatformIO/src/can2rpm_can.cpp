#include "can2rpm_defs.h"

// ─────────────────────────────────────────────────────────────────
// CAN (TWAI) input
//
// The controller runs in NORMAL mode so it can ACK the ECU when it is the
// only other node on the bus. Nothing here ever recovered the controller,
// so one bus-off event (cranking dips, a loose splice, ground noise) left
// it deaf until the next power cycle: the UI showed "CAN: Unhealthy" and
// the RPM stayed at 0. canSupervise() now watches the controller state and
// brings it back on its own, and a failed driver install is retried.
// ─────────────────────────────────────────────────────────────────

static constexpr uint32_t canRxQueueLen      = 32;   // was the IDF default of 5
static constexpr uint32_t canSuperviseMs     = 100;  // controller state poll
static constexpr uint32_t canInstallRetryMs  = 1000; // retry a failed install/start

static volatile bool     canDriverInstalled = false;
static volatile bool     canRecovering      = false;
static uint32_t          lastSuperviseMs    = 0;
static uint32_t          lastInstallTryMs   = 0;
static twai_status_info_t lastStatus        = {};

static void twaiReceiveTask(void* arg);

static bool canInstallAndStart() {
    lastInstallTryMs = millis();

    twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(
        (gpio_num_t)pinTX_CAN,    // TX → SN65HVD230 CAN_TX (pin 16)
        (gpio_num_t)pinRX_CAN,    // RX → SN65HVD230 CAN_RX (pin 17)
        TWAI_MODE_NORMAL);
    g_config.rx_queue_len = canRxQueueLen;

    twai_timing_config_t  t_config = TWAI_TIMING_CONFIG_500KBITS();
    twai_filter_config_t  f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    if (!canDriverInstalled) {
        DEBUG_PRINTLN("TWAI: installing driver...");
        if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK) {
            DEBUG_PRINTLN("TWAI: driver install failed");
            return false;
        }
        canDriverInstalled = true;
    }

    DEBUG_PRINTLN("TWAI: starting driver...");
    if (twai_start() != ESP_OK) {
        DEBUG_PRINTLN("TWAI: start failed");
        return false;
    }

    DEBUG_PRINTLN("TWAI: initialised at 500 kbps");
    return true;
}

void canInit() {
    DEBUG_PRINTLN("TWAI: configuring...");
    canInstallAndStart();
}

// Called from the RX task roughly every canSuperviseMs.
void canSupervise() {
    const uint32_t now = millis();
    if ((now - lastSuperviseMs) < canSuperviseMs) {
        return;
    }
    lastSuperviseMs = now;

    if (!canDriverInstalled) {
        if ((now - lastInstallTryMs) >= canInstallRetryMs) {
            canInstallAndStart();
        }
        return;
    }

    twai_status_info_t st;
    if (twai_get_status_info(&st) != ESP_OK) {
        return;
    }
    lastStatus = st;

    switch (st.state) {
        case TWAI_STATE_BUS_OFF:
            // Controller has disconnected itself from the bus. Start the
            // standard recovery (128 x 11 recessive bits); it ends in STOPPED.
            if (!canRecovering) {
                if (twai_initiate_recovery() == ESP_OK) {
                    canRecovering = true;
                    canBusOffCount++;
                    DEBUG_PRINTLN("TWAI: bus-off, recovering");
                }
            }
            break;

        case TWAI_STATE_STOPPED:
            // Either recovery finished or a previous start failed.
            if ((now - lastInstallTryMs) >= (canRecovering ? 0 : canInstallRetryMs)) {
                lastInstallTryMs = now;
                if (twai_start() == ESP_OK) {
                    DEBUG_PRINTLN("TWAI: restarted");
                }
            }
            canRecovering = false;
            break;

        case TWAI_STATE_RECOVERING:
            break;

        case TWAI_STATE_RUNNING:
        default:
            canRecovering = false;
            break;
    }
}

const char* canStateName() {
    if (!canDriverInstalled) return "no driver";
    switch (lastStatus.state) {
        case TWAI_STATE_STOPPED:    return "stopped";
        case TWAI_STATE_RUNNING:    return "running";
        case TWAI_STATE_BUS_OFF:    return "bus-off";
        case TWAI_STATE_RECOVERING: return "recovering";
        default:                    return "unknown";
    }
}

void canGetCounters(uint32_t& txErr, uint32_t& rxErr, uint32_t& rxMissed, uint32_t& busErr) {
    txErr    = lastStatus.tx_error_counter;
    rxErr    = lastStatus.rx_error_counter;
    rxMissed = lastStatus.rx_missed_count + lastStatus.rx_overrun_count;
    busErr   = lastStatus.bus_error_count;
}

void startCanReceiveTask() {
    // Above the web/housekeeping tasks so the 32-deep queue is drained
    // promptly; the task blocks on the queue, so it never starves anything.
    xTaskCreate(twaiReceiveTask, "twai_rx", 3072, NULL, 4, NULL);
}

static void twaiReceiveTask(void* arg) {
    twai_message_t rx_frame;
    while (1) {
        if (canDriverInstalled &&
            twai_receive(&rx_frame, pdMS_TO_TICKS(20)) == ESP_OK) {
            onBodyRX(rx_frame);
        } else if (!canDriverInstalled) {
            vTaskDelay(pdMS_TO_TICKS(20));
        }
        canSupervise();
    }
    vTaskDelete(NULL);  // should never reach here
}

void onBodyRX(const twai_message_t& rx_frame) {
    CAN_DEBUG_PRINT("CAN ID: 0x");
    CAN_DEBUG_PRINT_HEX(rx_frame.identifier);
    CAN_DEBUG_PRINT("  DLC: ");
    CAN_DEBUG_PRINT(rx_frame.data_length_code);
    CAN_DEBUG_PRINT("  Data:");
    for (uint8_t i = 0; i < rx_frame.data_length_code; i++) {
        CAN_DEBUG_PRINT(' ');
        CAN_DEBUG_PRINT_HEX(rx_frame.data[i]);
    }
    CAN_DEBUG_PRINTLN();

    if (rx_frame.rtr) {
        return;   // remote frames carry no data
    }

    // Any received CAN frame counts as bus activity.
    const uint32_t now = millis();
    lastCAN = now;
    canFrameCount++;

    if (ecuMode == 0) {
        if (!rx_frame.extd && rx_frame.identifier == MOTOR1_ID && rx_frame.data_length_code >= 4) {
            // Bosch ME7.x default decode: bytes 2-3 little-endian, 0.25 rpm/bit.
            int32_t calc = (int32_t)((((uint32_t)rx_frame.data[3] << 8) | rx_frame.data[2]) / 4);
            rpmTruth = (calc >= 0 && calc <= 9000);
            vehicleRPM = rpmTruth ? (uint16_t)calc : 0;
            lastRpmFrame = now;
            DEBUG_PRINTF("vehicleRPM (OEM): %u\n", (unsigned)vehicleRPM);
        }
    } else {
        if (rx_frame.identifier == aftermarketCanId && rx_frame.data_length_code >= 8) {
            uint8_t lo = aftermarketByteLow;
            uint8_t hi = aftermarketByteHigh;
            if (lo > 7) lo = 2;
            if (hi > 7) hi = 3;

            uint16_t raw = (uint16_t)(((uint16_t)rx_frame.data[hi] << 8) | rx_frame.data[lo]);
            int64_t scaled = ((int64_t)raw * (int64_t)aftermarketMultiplierFx) / aftermarketMultiplierScale;
            int32_t calc = (int32_t)(scaled + (int64_t)aftermarketAddition);
            rpmTruth = (calc >= 0 && calc <= 9000);
            vehicleRPM = rpmTruth ? (uint16_t)calc : 0;
            lastRpmFrame = now;
            DEBUG_PRINTF("vehicleRPM (Non-OEM): %u\n", (unsigned)vehicleRPM);
        }
    }
}
