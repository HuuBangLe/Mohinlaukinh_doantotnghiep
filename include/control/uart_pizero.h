#ifndef UART_PIZERO_H
#define UART_PIZERO_H

#include <stdint.h>
#include <stdbool.h>
#include "hardware/uart.h"
#include "cmd_control.h"

#define UART_FRAME_HEADER_1     0xAA
#define UART_FRAME_HEADER_2     0x55

// Mã loại gói tin giữa Pi Zero và Pico
#define PKT_TYPE_COMMAND        0x01   // Pi Zero -> Pico (Lệnh điều khiển)
#define PKT_TYPE_FEEDBACK       0x02   // Pico -> Pi Zero (Telemetry phản hồi)

/**
 * @brief Khởi tạo UART với chế độ ngắt nhận RX FIFO (Dùng cho cả 2 bo)
 * @param uart_id Con trỏ UART (uart0 hoặc uart1)
 * @param baudrate Tốc độ baud (115200)
 * @param tx_pin Chân GPIO TX
 * @param rx_pin Chân GPIO RX
 */
void uart_comm_init(uart_inst_t *uart_id, uint32_t baudrate, uint tx_pin, uint rx_pin);

/**
 * @brief Pi Zero gọi hàm này để bắn lệnh điều khiển sang Pico
 */
void uart_comm_send_command(const RemoteCommand_t *cmd);

/**
 * @brief Pico gọi hàm này để gửi Telemetry cảm biến về lại cho Pi Zero
 */
void uart_comm_send_feedback(const RobotFeedback_t *fb);


/**
 * @brief Pico gọi hàm này trong vòng lặp chính để nhận lệnh từ Pi Zero
 * @return true nếu đã nhận và kiểm tra CRC khớp đúng gói RemoteCommand_t
 */
bool uart_comm_receive_command(RemoteCommand_t *cmd);

/**
 * @brief Pi Zero gọi hàm này trong vòng lặp chính để nhận phản hồi từ Pico
 * @return true nếu đã nhận và kiểm tra CRC khớp đúng gói RobotFeedback_t
 */
bool uart_comm_receive_feedback(RobotFeedback_t *fb);

#endif // UART_PIZERO_H