#include "uart_pizero.h"
#include "hardware/irq.h"
#include "hardware/uart.h"
#include "pico/stdlib.h"
#include <string.h>

#define RING_BUF_SIZE 256

static uart_inst_t *s_uart = NULL;
static uint8_t s_rx_ring[RING_BUF_SIZE];
static volatile uint16_t s_head = 0;
static volatile uint16_t s_tail = 0;

typedef enum {
    STATE_WAIT_HEADER_1 = 0,
    STATE_WAIT_HEADER_2,
    STATE_WAIT_TYPE,
    STATE_WAIT_LEN,
    STATE_WAIT_PAYLOAD,
    STATE_WAIT_CRC_LOW,
    STATE_WAIT_CRC_HIGH
} rx_state_t;

// Thuật toán kiểm tra lỗi CRC16 CCITT
static uint16_t crc16_ccitt(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 0x8000) {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc = crc << 1;
            }
        }
    }
    return crc;
}

// Ngắt nhận ký tự UART đưa vào Ringbuffer
static void on_uart_rx_irq(void) {
    uint8_t max_bytes = 32; // Khống chế tối đa 32 byte (bằng cỡ FIFO) để tránh nghẽn CPU

    while (uart_is_readable(s_uart) && max_bytes--) {
        uint8_t ch = uart_getc(s_uart);
        uint16_t next_head = (s_head + 1) % RING_BUF_SIZE;
        if (next_head != s_tail) {
            s_rx_ring[s_head] = ch;
            s_head = next_head;
        }
    }

    // Xóa các cờ ngắt lỗi phần cứng (Overrun / Break / Parity / Framing) nếu có để chống kẹt ngắt
    uart_get_hw(s_uart)->icr = UART_UARTICR_OEIC_BITS | UART_UARTICR_BEIC_BITS |
                               UART_UARTICR_PEIC_BITS | UART_UARTICR_FEIC_BITS |
                               UART_UARTICR_RTIC_BITS;
}

void uart_comm_init(uart_inst_t *uart_id, uint32_t baudrate, uint tx_pin, uint rx_pin) {
    s_uart = uart_id;
    s_head = 0;
    s_tail = 0;

    uart_init(s_uart, baudrate);

    gpio_set_function(tx_pin, GPIO_FUNC_UART);
    gpio_set_function(rx_pin, GPIO_FUNC_UART);
    gpio_pull_up(rx_pin); // Chống nhiễu thả nổi khi dây RX hở hoặc board kia chưa boot

    uart_set_hw_flow(s_uart, false, false);
    uart_set_format(s_uart, 8, 1, UART_PARITY_NONE);
    uart_set_fifo_enabled(s_uart, true);

    uint uart_irq = (uart_get_index(s_uart) == 0) ? UART0_IRQ : UART1_IRQ;

    irq_set_exclusive_handler(uart_irq, on_uart_rx_irq);
    irq_set_enabled(uart_irq, true);
    uart_set_irq_enables(s_uart, true, false);
}

// Hàm truyền gói lệnh từ Pi Zero sang Pico
void uart_comm_send_command(const RemoteCommand_t *cmd) {
    if (s_uart == NULL || cmd == NULL) return;

    uint8_t header[4] = {
        UART_FRAME_HEADER_1,
        UART_FRAME_HEADER_2,
        PKT_TYPE_COMMAND,
        (uint8_t)sizeof(RemoteCommand_t)
    };

    uint16_t crc = crc16_ccitt((const uint8_t *)cmd, sizeof(RemoteCommand_t));
    uint8_t crc_bytes[2] = { (uint8_t)(crc & 0xFF), (uint8_t)(crc >> 8) };

    uart_write_blocking(s_uart, header, 4);
    uart_write_blocking(s_uart, (const uint8_t *)cmd, sizeof(RemoteCommand_t));
    uart_write_blocking(s_uart, crc_bytes, 2);
}

// Hàm truyền gói Telemetry từ Pico về Pi Zero
void uart_comm_send_feedback(const RobotFeedback_t *fb) {
    if (s_uart == NULL || fb == NULL) return;

    uint8_t header[4] = {
        UART_FRAME_HEADER_1,
        UART_FRAME_HEADER_2,
        PKT_TYPE_FEEDBACK,
        (uint8_t)sizeof(RobotFeedback_t)
    };

    uint16_t crc = crc16_ccitt((const uint8_t *)fb, sizeof(RobotFeedback_t));
    uint8_t crc_bytes[2] = { (uint8_t)(crc & 0xFF), (uint8_t)(crc >> 8) };

    uart_write_blocking(s_uart, header, 4);
    uart_write_blocking(s_uart, (const uint8_t *)fb, sizeof(RobotFeedback_t));
    uart_write_blocking(s_uart, crc_bytes, 2);
}

// Dùng cho Pico: Bóc tách gói lệnh từ Pi Zero
bool uart_comm_receive_command(RemoteCommand_t *cmd) {
    if (cmd == NULL) return false;

    static rx_state_t state = STATE_WAIT_HEADER_1;
    static uint8_t payload_len = 0;
    static uint8_t rx_cnt = 0;
    static uint8_t rx_buf[sizeof(RemoteCommand_t)];
    static uint8_t crc_low = 0;

    while (s_tail != s_head) {
        uint8_t b = s_rx_ring[s_tail];
        s_tail = (s_tail + 1) % RING_BUF_SIZE;

        switch (state) {
            case STATE_WAIT_HEADER_1:
                if (b == UART_FRAME_HEADER_1) state = STATE_WAIT_HEADER_2;
                break;

            case STATE_WAIT_HEADER_2:
                if (b == UART_FRAME_HEADER_2) state = STATE_WAIT_TYPE;
                else if (b == UART_FRAME_HEADER_1) state = STATE_WAIT_HEADER_2; // Giữ nhịp nếu trùng Header 1
                else state = STATE_WAIT_HEADER_1;
                break;

            case STATE_WAIT_TYPE:
                if (b == PKT_TYPE_COMMAND) state = STATE_WAIT_LEN;
                else if (b == UART_FRAME_HEADER_1) state = STATE_WAIT_HEADER_2;
                else state = STATE_WAIT_HEADER_1;
                break;

            case STATE_WAIT_LEN:
                if (b == sizeof(RemoteCommand_t)) {
                    payload_len = b;
                    rx_cnt = 0;
                    state = STATE_WAIT_PAYLOAD;
                } else {
                    state = (b == UART_FRAME_HEADER_1) ? STATE_WAIT_HEADER_2 : STATE_WAIT_HEADER_1;
                }
                break;

            case STATE_WAIT_PAYLOAD:
                rx_buf[rx_cnt++] = b;
                if (rx_cnt >= payload_len) {
                    state = STATE_WAIT_CRC_LOW;
                }
                break;

            case STATE_WAIT_CRC_LOW:
                crc_low = b;
                state = STATE_WAIT_CRC_HIGH;
                break;

            case STATE_WAIT_CRC_HIGH: {
                uint16_t received_crc = ((uint16_t)b << 8) | crc_low;
                uint16_t calc_crc = crc16_ccitt(rx_buf, payload_len);
                state = STATE_WAIT_HEADER_1;

                if (received_crc == calc_crc) {
                    memcpy(cmd, rx_buf, sizeof(RemoteCommand_t));
                    return true;
                }
                break;
            }

            default:
                state = STATE_WAIT_HEADER_1;
                break;
        }
    }
    return false;
}

// Dùng cho Pi Zero: Bóc tách gói Telemetry từ Pico
bool uart_comm_receive_feedback(RobotFeedback_t *fb) {
    if (fb == NULL) return false;

    static rx_state_t state = STATE_WAIT_HEADER_1;
    static uint8_t payload_len = 0;
    static uint8_t rx_cnt = 0;
    static uint8_t rx_buf[sizeof(RobotFeedback_t)];
    static uint8_t crc_low = 0;

    while (s_tail != s_head) {
        uint8_t b = s_rx_ring[s_tail];
        s_tail = (s_tail + 1) % RING_BUF_SIZE;

        switch (state) {
            case STATE_WAIT_HEADER_1:
                if (b == UART_FRAME_HEADER_1) state = STATE_WAIT_HEADER_2;
                break;

            case STATE_WAIT_HEADER_2:
                if (b == UART_FRAME_HEADER_2) state = STATE_WAIT_TYPE;
                else if (b == UART_FRAME_HEADER_1) state = STATE_WAIT_HEADER_2;
                else state = STATE_WAIT_HEADER_1;
                break;

            case STATE_WAIT_TYPE:
                if (b == PKT_TYPE_FEEDBACK) state = STATE_WAIT_LEN;
                else if (b == UART_FRAME_HEADER_1) state = STATE_WAIT_HEADER_2;
                else state = STATE_WAIT_HEADER_1;
                break;

            case STATE_WAIT_LEN:
                if (b == sizeof(RobotFeedback_t)) {
                    payload_len = b;
                    rx_cnt = 0;
                    state = STATE_WAIT_PAYLOAD;
                } else {
                    state = (b == UART_FRAME_HEADER_1) ? STATE_WAIT_HEADER_2 : STATE_WAIT_HEADER_1;
                }
                break;

            case STATE_WAIT_PAYLOAD:
                rx_buf[rx_cnt++] = b;
                if (rx_cnt >= payload_len) {
                    state = STATE_WAIT_CRC_LOW;
                }
                break;

            case STATE_WAIT_CRC_LOW:
                crc_low = b;
                state = STATE_WAIT_CRC_HIGH;
                break;

            case STATE_WAIT_CRC_HIGH: {
                uint16_t received_crc = ((uint16_t)b << 8) | crc_low;
                uint16_t calc_crc = crc16_ccitt(rx_buf, payload_len);
                state = STATE_WAIT_HEADER_1;

                if (received_crc == calc_crc) {
                    memcpy(fb, rx_buf, sizeof(RobotFeedback_t));
                    return true;
                }
                break;
            }

            default:
                state = STATE_WAIT_HEADER_1;
                break;
        }
    }
    return false;
}