#include "nrf24l01.h"
#include "hardware/spi.h"
#include "hardware/gpio.h"
#include "pico/stdlib.h"
#include <string.h>

static nrf24_config_t s_cfg;
static uint8_t s_payload_len = 32;
static uint8_t s_rx_addr[5] = {0};

static volatile bool s_nrf_irq_flag = false;

static inline void csn_low(void)  { gpio_put(s_cfg.csn_pin, 0); }
static inline void csn_high(void) { gpio_put(s_cfg.csn_pin, 1); }
static inline void ce_low(void)   { gpio_put(s_cfg.ce_pin, 0); }
static inline void ce_high(void)  { gpio_put(s_cfg.ce_pin, 1); }

static void nrf24_write_register(uint8_t reg, uint8_t value) {
    uint8_t cmd[2];
    cmd[0] = NRF_CMD_W_REGISTER | (reg & 0x1F);
    cmd[1] = value;
    csn_low();
    spi_write_blocking(s_cfg.spi, cmd, 2);
    csn_high();
}

static uint8_t nrf24_read_register(uint8_t reg) {
    uint8_t cmd = NRF_CMD_R_REGISTER | (reg & 0x1F);
    uint8_t value = 0;
    csn_low();
    spi_write_blocking(s_cfg.spi, &cmd, 1);
    spi_read_blocking(s_cfg.spi, 0xFF, &value, 1);
    csn_high();
    return value;
}

static void nrf24_write_buffer(uint8_t cmd, const uint8_t *buf, uint8_t len) {
    csn_low();
    spi_write_blocking(s_cfg.spi, &cmd, 1);
    spi_write_blocking(s_cfg.spi, buf, len);
    csn_high();
}

static void nrf24_read_buffer(uint8_t cmd, uint8_t *buf, uint8_t len) {
    csn_low();
    spi_write_blocking(s_cfg.spi, &cmd, 1);
    spi_read_blocking(s_cfg.spi, 0xFF, buf, len);
    csn_high();
}

static void nrf24_send_command(uint8_t cmd) {
    csn_low();
    spi_write_blocking(s_cfg.spi, &cmd, 1);
    csn_high();
}

void nrf24_handle_irq(uint gpio, uint32_t events) {
    if (gpio == s_cfg.irq_pin && (events & GPIO_IRQ_EDGE_FALL)) {
        s_nrf_irq_flag = true;
    }
}

bool nrf24_has_irq_flag(void) {
    return s_nrf_irq_flag;
}

void nrf24_clear_irq_flag(void) {
    s_nrf_irq_flag = false;
}

uint8_t nrf24_get_status_clear_irq(void) {
    uint8_t status = nrf24_read_register(NRF_REG_STATUS);
    nrf24_write_register(NRF_REG_STATUS, NRF_MASK_RX_DR | NRF_MASK_TX_DS | NRF_MASK_MAX_RT);
    s_nrf_irq_flag = false;
    return status;
}

bool nrf24_init(const nrf24_config_t *cfg, uint8_t channel) {
    s_cfg = *cfg;
    s_nrf_irq_flag = false;

    gpio_init(s_cfg.ce_pin);
    gpio_set_dir(s_cfg.ce_pin, GPIO_OUT);
    ce_low();

    gpio_init(s_cfg.csn_pin);
    gpio_set_dir(s_cfg.csn_pin, GPIO_OUT);
    csn_high();

    gpio_init(s_cfg.irq_pin);
    gpio_set_dir(s_cfg.irq_pin, GPIO_IN);
    gpio_pull_up(s_cfg.irq_pin);

    spi_init(s_cfg.spi, SPI_FREQUENCY_KHZ * 1000);
    gpio_set_function(s_cfg.sck_pin, GPIO_FUNC_SPI);
    gpio_set_function(s_cfg.tx_pin, GPIO_FUNC_SPI);
    gpio_set_function(s_cfg.rx_pin, GPIO_FUNC_SPI);

    sleep_ms(100);

    nrf24_write_register(NRF_REG_RF_CH, channel);
    if (nrf24_read_register(NRF_REG_RF_CH) != channel) {
        return false;
    }

    nrf24_write_register(NRF_REG_SETUP_RETR, (0x05 << 4) | 0x0F);
    nrf24_write_register(NRF_REG_RF_SETUP, 0x06); // 1Mbps, 0dBm

    // Bật Auto-ACK và mở Pipe 0
    nrf24_write_register(NRF_REG_EN_AA, 0x01);
    nrf24_write_register(NRF_REG_EN_RXADDR, 0x01);

    // BẬT TÍNH NĂNG DYNAMIC PAYLOAD VÀ ACK PAYLOAD TRÊN THANH GHI FEATURE & DYNPD
    // Bit 2: EN_DPL (Dynamic Payload), Bit 1: EN_ACK_PAY (ACK Payload) -> 0x06
    nrf24_write_register(NRF_REG_FEATURE, 0x06);
    nrf24_write_register(NRF_REG_DYNPD, 0x01); // Bật DPL cho Pipe 0

    nrf24_write_register(NRF_REG_STATUS, NRF_MASK_RX_DR | NRF_MASK_TX_DS | NRF_MASK_MAX_RT);
    nrf24_send_command(NRF_CMD_FLUSH_TX);
    nrf24_send_command(NRF_CMD_FLUSH_RX);

    // Mở nguồn, cấu hình CRC 2-byte
    nrf24_write_register(NRF_REG_CONFIG, (1 << 3) | (1 << 2) | (1 << 1));
    sleep_ms(2);

    return true;
}

void nrf24_open_rx_pipe(const uint8_t *address, uint8_t payload_len) {
    memcpy(s_rx_addr, address, 5);
    s_payload_len = (payload_len > 32) ? 32 : payload_len;
    nrf24_write_buffer(NRF_CMD_W_REGISTER | NRF_REG_RX_ADDR_P0, address, 5);
    // Để Auto-ACK phát về đúng địa chỉ, TX_ADDR của Pico cũng phải trùng với Pipe 0
    nrf24_write_buffer(NRF_CMD_W_REGISTER | NRF_REG_TX_ADDR, address, 5);
    nrf24_write_register(NRF_REG_RX_PW_P0, s_payload_len);
}

void nrf24_start_listening(void) {
    uint8_t cfg = nrf24_read_register(NRF_REG_CONFIG);
    cfg |= (1 << 0); // PRIM_RX = 1
    nrf24_write_register(NRF_REG_CONFIG, cfg);

    nrf24_write_register(NRF_REG_STATUS, NRF_MASK_RX_DR | NRF_MASK_TX_DS | NRF_MASK_MAX_RT);
    ce_high();
    sleep_us(130);
}

void nrf24_stop_listening(void) {
    ce_low();
    uint8_t cfg = nrf24_read_register(NRF_REG_CONFIG);
    cfg &= ~(1 << 0); // PRIM_RX = 0
    nrf24_write_register(NRF_REG_CONFIG, cfg);
    sleep_us(130);
}

#define NRF_FIFO_RX_EMPTY  (1 << 0)

bool nrf24_data_available(void) {
    uint8_t fifo_status = nrf24_read_register(NRF_REG_FIFO_STATUS);
    return (fifo_status & NRF_FIFO_RX_EMPTY) == 0;
}

void nrf24_read_packet(void *data, uint8_t len) {
    if (len > s_payload_len) len = s_payload_len;
    nrf24_read_buffer(NRF_CMD_R_RX_PAYLOAD, (uint8_t *)data, len);
    nrf24_write_register(NRF_REG_STATUS, NRF_MASK_RX_DR);
}

// Hàm ghi ACK Payload
void nrf24_write_ack_payload(uint8_t pipe, const void *data, uint8_t len) {
    if (len > 32) len = 32;
    uint8_t cmd = NRF_CMD_W_ACK_PAYLOAD | (pipe & 0x07);
    nrf24_write_buffer(cmd, (const uint8_t *)data, len);
}