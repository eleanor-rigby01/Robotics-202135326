#include "lidar_scan.hpp"

#include "driver/uart.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

namespace {
constexpr uart_port_t UART_PORT = UART_NUM_2;
constexpr int RX_PIN = 16;
constexpr int PACKET_SIZE = 47;
struct Sweep { uint16_t millimetres[LIDAR_BINS]; };
QueueHandle_t completed_sweeps;

uint16_t read_u16(const uint8_t *data)
{
    return data[0] | (uint16_t(data[1]) << 8);
}

bool valid_crc(const uint8_t *packet)
{
    uint8_t crc = 0;
    for (int i = 0; i < PACKET_SIZE - 1; ++i) {
        crc ^= packet[i];
        for (int bit = 0; bit < 8; ++bit) {
            crc = (crc & 0x80) ? uint8_t((crc << 1) ^ 0x4d) : uint8_t(crc << 1);
        }
    }
    return crc == packet[PACKET_SIZE - 1];
}

void lidar_task(void *)
{
    uint8_t input[128], packet[PACKET_SIZE];
    size_t used = 0;
    int previous_angle = -1;
    bool started_sweep = false;
    Sweep sweep{};
    for (;;) {
        const int count = uart_read_bytes(UART_PORT, input, sizeof(input), pdMS_TO_TICKS(20));
        if (count <= 0) {
            used = 0;
            previous_angle = -1;
            started_sweep = false;
            sweep = {};
            continue;
        }
        for (int byte = 0; byte < count; ++byte) {
            const uint8_t value = input[byte];
            if (used == 0 && value != 0x54) continue;
            if (used == 1 && value != 0x2c) {
                used = value == 0x54 ? 1 : 0;
                continue;
            }
            packet[used++] = value;
            if (used != sizeof(packet)) continue;
            used = 0;
            if (!valid_crc(packet)) continue;

            const int start = read_u16(packet + 4);
            const int end = read_u16(packet + 42);
            if (start >= 36000 || end >= 36000) continue;
            const int span = (end - start + 36000) % 36000;
            for (int point = 0; point < 12; ++point) {
                // The packet holds 12 measurements across 11 angular intervals.
                const int angle = (start + point * span / 11) % 36000;
                if (previous_angle > 30000 && angle < 6000) {
                    if (started_sweep) xQueueOverwrite(completed_sweeps, &sweep);
                    started_sweep = true;
                    sweep = {};
                }
                previous_angle = angle;
                const int bin = ((angle + 100) / 200) % LIDAR_BINS;
                const uint16_t distance = read_u16(packet + 6 + 3 * point);
                auto &nearest = sweep.millimetres[bin];
                if (distance && (!nearest || distance < nearest)) nearest = distance;
            }
        }
    }
}
}  // namespace

void start_lidar()
{
    uart_config_t config{};
    config.baud_rate = 230400;
    config.data_bits = UART_DATA_8_BITS;
    config.parity = UART_PARITY_DISABLE;
    config.stop_bits = UART_STOP_BITS_1;
    config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    config.source_clk = UART_SCLK_DEFAULT;
    ESP_ERROR_CHECK(uart_param_config(UART_PORT, &config));
    ESP_ERROR_CHECK(uart_set_pin(UART_PORT, UART_PIN_NO_CHANGE, RX_PIN,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(uart_driver_install(UART_PORT, 4096, 0, 0, nullptr, 0));

    completed_sweeps = xQueueCreate(1, sizeof(Sweep));
    ESP_ERROR_CHECK(completed_sweeps ? ESP_OK : ESP_ERR_NO_MEM);
    const auto started = xTaskCreate(lidar_task, "lidar", 4096, nullptr, 5, nullptr);
    ESP_ERROR_CHECK(started == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
}

bool take_lidar_scan(uint16_t (&millimetres)[LIDAR_BINS])
{
    return xQueueReceive(completed_sweeps, millimetres, 0) == pdPASS;
}
