#include "twai_bus.h"

namespace bus {

static bool     s_running = false;
static uint16_t s_rate = 0;
static bool     s_listen = false;

bool begin(uint16_t kbps, bool listenOnly) {
    end();
    twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(
        (gpio_num_t)PIN_CAN_TX, (gpio_num_t)PIN_CAN_RX,
        listenOnly ? TWAI_MODE_LISTEN_ONLY : TWAI_MODE_NORMAL);
    g.rx_queue_len = 64;
    g.tx_queue_len = 16;
    twai_timing_config_t t;
    switch (kbps) {
        case 125:  t = TWAI_TIMING_CONFIG_125KBITS();  break;
        case 250:  t = TWAI_TIMING_CONFIG_250KBITS();  break;
        case 500:  t = TWAI_TIMING_CONFIG_500KBITS();  break;
        case 1000: t = TWAI_TIMING_CONFIG_1MBITS();    break;
        default:   return false;
    }
    twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
    if (twai_driver_install(&g, &t, &f) != ESP_OK) return false;
    if (twai_start() != ESP_OK) { twai_driver_uninstall(); return false; }
    s_running = true; s_rate = kbps; s_listen = listenOnly;
    return true;
}

void end() {
    if (!s_running) return;
    twai_stop();
    twai_driver_uninstall();
    s_running = false; s_rate = 0;
}

uint16_t rate()       { return s_rate; }
bool     listenOnly() { return s_listen; }

bool send(uint32_t id, const uint8_t* data, uint8_t len, bool extended, uint32_t timeoutMs) {
    if (!s_running || s_listen || len > 8) return false;
    twai_message_t m = {};
    m.identifier = id;
    m.extd = extended ? 1 : 0;
    m.data_length_code = len;
    memcpy(m.data, data, len);
    twai_status_info_t st;
    if (twai_get_status_info(&st) == ESP_OK && st.state == TWAI_STATE_BUS_OFF) twai_initiate_recovery();
    return twai_transmit(&m, pdMS_TO_TICKS(timeoutMs)) == ESP_OK;
}

bool recv(twai_message_t& m, uint32_t timeoutMs) {
    if (!s_running) return false;
    return twai_receive(&m, pdMS_TO_TICKS(timeoutMs)) == ESP_OK;
}

void flushRx() {
    twai_message_t m;
    while (recv(m, 0)) {}
}

void printFrame(const char* tag, const twai_message_t& m) {
    Serial.printf("%s %s %08lX [%d]", tag, m.extd ? "X" : "S", (unsigned long)m.identifier, m.data_length_code);
    for (int i = 0; i < m.data_length_code && i < 8; ++i) Serial.printf(" %02X", m.data[i]);
    Serial.println();
}

} // namespace bus
