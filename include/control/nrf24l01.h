#ifndef NRF24L01_H
#define NRF24L01_H

#include <stdbool.h>
#include <stdint.h>
#include "hardware/spi.h"

#define SPI_FREQUENCY_KHZ 8000

// Địa chỉ các thanh ghi của nrf24l01
#define NRF_REG_CONFIG              0x00
#define NRF_REG_EN_AA               0x01
#define NRF_REG_EN_RXADDR           0x02
#define NRF_REG_SETUP_AW            0x03
#define NRF_REG_SETUP_RETR          0x04
#define NRF_REG_RF_CH               0x05
#define NRF_REG_RF_SETUP            0x06
#define NRF_REG_STATUS              0x07
#define NRF_REG_RX_ADDR_P0          0x0A
#define NRF_REG_TX_ADDR             0x10
#define NRF_REG_RX_PW_P0            0x11
#define NRF_REG_FIFO_STATUS         0x17
#define NRF_REG_DYNPD               0x1C  // Bật dynamic payload từng pipe
#define NRF_REG_FEATURE             0x1D  // Bật tính năng nâng cao (ACK Payload)

// Tập lệnh SPI
#define NRF_CMD_R_REGISTER          0x00
#define NRF_CMD_W_REGISTER          0x20
#define NRF_CMD_R_RX_PAYLOAD        0x61
#define NRF_CMD_W_TX_PAYLOAD        0xA0
#define NRF_CMD_FLUSH_TX            0xE1
#define NRF_CMD_FLUSH_RX            0xE2
#define NRF_CMD_W_ACK_PAYLOAD       0xA8  // Nạp dữ liệu vào gói ACK (0xA8 | pipe)
#define NRF_CMD_NOP                 0xFF

// Các cờ trạng thái
#define NRF_MASK_RX_DR              (1 << 6) // Đã nhận dữ liệu mới
#define NRF_MASK_TX_DS              (1 << 5) // Đã gửi thành công (nhận được ACK)
#define NRF_MASK_MAX_RT             (1 << 4) // Quá số lần thử lại tối đa

typedef struct {
    spi_inst_t *spi;
    uint sck_pin;
    uint tx_pin;    // MOSI
    uint rx_pin;    // MISO
    uint csn_pin;   // Chip Select Not
    uint ce_pin;    // Chip Enable
    uint irq_pin;   // Chân ngắt ngoài IRQ (GP28)
} nrf24_config_t;

// Khởi tạo phần cứng và kiểm tra kết nối với NRF24L01 (đã tự bật tính năng ACK Payload)
bool nrf24_init(const nrf24_config_t *cfg, uint8_t channel);

void nrf24_handle_irq(uint gpio, uint32_t events);
bool nrf24_has_irq_flag(void);
void nrf24_clear_irq_flag(void);
uint8_t nrf24_get_status_clear_irq(void);

void nrf24_open_rx_pipe(const uint8_t *address, uint8_t payload_len);
void nrf24_start_listening(void);
void nrf24_stop_listening(void);

bool nrf24_data_available(void);
void nrf24_read_packet(void *data, uint8_t len);

// HÀM MỚI: Nạp gói dữ liệu phản hồi vào gói ACK trên pipe chỉ định (Pipe 0 mặc định)
void nrf24_write_ack_payload(uint8_t pipe, const void *data, uint8_t len);

#endif // NRF24L01_H