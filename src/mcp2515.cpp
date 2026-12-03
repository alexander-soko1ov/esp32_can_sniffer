#include "mcp2515.h"

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// --- Команды SPI ---
#define CMD_RESET 0xC0
#define CMD_READ 0x03
#define CMD_WRITE 0x02
#define CMD_BITMOD 0x05
#define CMD_READ_RX0 0x90
#define CMD_READ_RX1 0x94
#define CMD_RTS_TXB0 0x81

// --- Регистры ---
#define REG_CANSTAT 0x0E
#define REG_CANCTRL 0x0F
#define REG_CNF3 0x28
#define REG_CNF2 0x29
#define REG_CNF1 0x2A
#define REG_CANINTE 0x2B
#define REG_CANINTF 0x2C
#define REG_TXB0CTRL 0x30
#define REG_TXB0SIDH 0x31
#define REG_RXB0CTRL 0x60
#define REG_RXB1CTRL 0x70
#define REG_RXM0SIDH 0x20
#define REG_RXM1SIDH 0x24
#define REG_RXF0SIDH 0x00

#define MODE_NORMAL 0x00
#define MODE_CONFIG 0x80

#define TXB_TXREQ 0x08
#define CANINTF_RX0IF 0x01
#define CANINTF_RX1IF 0x02

// Расширенный ID: SIDH SIDL EID8 EID0
#define SIDL_EXIDE 0x08

static esp_err_t xfer(mcp2515_t *d, const uint8_t *tx, uint8_t *rx,
                      size_t len) {
  spi_transaction_t t = {};
  t.length = len * 8;
  t.tx_buffer = tx;
  t.rx_buffer = rx;
  return spi_device_polling_transmit(d->spi, &t);
}

static esp_err_t write_regs(mcp2515_t *d, uint8_t reg, const uint8_t *v,
                            size_t n) {
  uint8_t buf[16];
  if (n > sizeof(buf) - 2)
    return ESP_ERR_INVALID_SIZE;
  buf[0] = CMD_WRITE;
  buf[1] = reg;
  memcpy(&buf[2], v, n);
  return xfer(d, buf, NULL, n + 2);
}

static esp_err_t write_reg(mcp2515_t *d, uint8_t reg, uint8_t v) {
  return write_regs(d, reg, &v, 1);
}

static uint8_t read_reg(mcp2515_t *d, uint8_t reg) {
  uint8_t tx[3] = {CMD_READ, reg, 0};
  uint8_t rx[3] = {};
  xfer(d, tx, rx, 3);
  return rx[2];
}

static esp_err_t bit_modify(mcp2515_t *d, uint8_t reg, uint8_t mask,
                            uint8_t val) {
  uint8_t tx[4] = {CMD_BITMOD, reg, mask, val};
  return xfer(d, tx, NULL, 4);
}

static esp_err_t set_mode(mcp2515_t *d, uint8_t mode) {
  bit_modify(d, REG_CANCTRL, 0xE0, mode);
  for (int i = 0; i < 20; i++) {
    if ((read_reg(d, REG_CANSTAT) & 0xE0) == mode)
      return ESP_OK;
    vTaskDelay(1);
  }
  return ESP_ERR_TIMEOUT;
}

// 29-битный ID -> 4 байта регистров (SIDH, SIDL, EID8, EID0)
static void id_to_regs(uint32_t id, uint8_t out[4]) {
  out[0] = (id >> 21) & 0xFF;                      // ID28..21
  out[1] = (((id >> 18) & 0x07) << 5) | SIDL_EXIDE // ID20..18
           | ((id >> 16) & 0x03);                  // ID17..16
  out[2] = (id >> 8) & 0xFF;                       // ID15..8
  out[3] = id & 0xFF;                              // ID7..0
}

static uint32_t regs_to_id(const uint8_t r[4], bool *ext) {
  *ext = (r[1] & SIDL_EXIDE) != 0;
  if (*ext) {
    return ((uint32_t)r[0] << 21) | ((uint32_t)(r[1] >> 5) << 18) |
           ((uint32_t)(r[1] & 0x03) << 16) | ((uint32_t)r[2] << 8) | r[3];
  }
  return ((uint32_t)r[0] << 3) | (r[1] >> 5);
}

esp_err_t mcp2515_init(mcp2515_t *dev, spi_host_device_t host, gpio_num_t cs,
                       gpio_num_t intr) {
  dev->cs = cs;
  dev->intr = intr;

  spi_device_interface_config_t cfg = {};
  cfg.clock_speed_hz = 5 * 1000 * 1000;
  cfg.mode = 0;
  cfg.spics_io_num = cs;
  cfg.queue_size = 4;
  esp_err_t err = spi_bus_add_device(host, &cfg, &dev->spi);
  if (err != ESP_OK)
    return err;

  gpio_config_t io = {};
  io.pin_bit_mask = 1ULL << intr;
  io.mode = GPIO_MODE_INPUT;
  io.pull_up_en = GPIO_PULLUP_ENABLE;
  gpio_config(&io);

  uint8_t rst = CMD_RESET;
  xfer(dev, &rst, NULL, 1);
  vTaskDelay(pdMS_TO_TICKS(10));

  return set_mode(dev, MODE_CONFIG);
}

esp_err_t mcp2515_set_bitrate_500k(mcp2515_t *dev, int osc_mhz) {
  uint8_t cnf1, cnf2, cnf3;
  if (osc_mhz == MCP2515_OSC_8MHZ) {
    cnf1 = 0x00;
    cnf2 = 0x90;
    cnf3 = 0x02;
  } else if (osc_mhz == MCP2515_OSC_8MHZ) {
    cnf1 = 0x00;
    cnf2 = 0xF0;
    cnf3 = 0x86;
  } else {
    return ESP_ERR_INVALID_ARG;
  }
  uint8_t v[3] = {cnf3, cnf2, cnf1}; // CNF3, CNF2, CNF1 подряд
  return write_regs(dev, REG_CNF3, v, 3);
}

esp_err_t mcp2515_accept_extended_only(mcp2515_t *dev) {
  // RXM=0b00: приём по фильтрам; в режиме 0b00 принимаются и std, и ext,
  // если фильтр совпал. Фильтры EXIDE=1 + маска с EXIDE пропускают только 29
  // бит.
  uint8_t mask[4] = {0x00, SIDL_EXIDE, 0x00, 0x00}; // маска только по EXIDE
  uint8_t flt[4] = {0x00, SIDL_EXIDE, 0x00, 0x00};  // фильтр: EXIDE=1
  write_regs(dev, REG_RXM0SIDH, mask, 4);
  write_regs(dev, REG_RXM1SIDH, mask, 4);
  for (int i = 0; i < 6; i++) {
    static const uint8_t base[6] = {0x00, 0x04, 0x08, 0x10, 0x14, 0x18};
    write_regs(dev, base[i], flt, 4);
  }
  // RXM=11 (приём всех кадров, фильтры отключены), BUKT=1 (rollover в RXB1).
  // Стандартные кадры отбрасываются программно по флагу EXIDE.
  write_reg(dev, REG_RXB0CTRL, 0x64);
  write_reg(dev, REG_RXB1CTRL, 0x60);
  write_reg(dev, REG_CANINTE, CANINTF_RX0IF | CANINTF_RX1IF);
  return ESP_OK;
}

esp_err_t mcp2515_set_normal(mcp2515_t *dev) {
  return set_mode(dev, MODE_NORMAL);
}
esp_err_t mcp2515_set_config(mcp2515_t *dev) {
  return set_mode(dev, MODE_CONFIG);
}

bool mcp2515_irq_pending(const mcp2515_t *dev) {
  // INT активен низким уровнем. На GPIO34/35 нет внутренней подтяжки,
  // нужен внешний резистор ~10 кОм к 3.3 В (на модулях MCP2515 он обычно есть).
  // SPI-транзакций в простое нет.
  return gpio_get_level(dev->intr) == 0;
}

esp_err_t mcp2515_send(mcp2515_t *dev, const mcp2515_frame_t *f) {
  if (f->dlc > 8)
    return ESP_ERR_INVALID_ARG;

  // Ждём освобождения TXB0
  int tries = 0;
  while (read_reg(dev, REG_TXB0CTRL) & TXB_TXREQ) {
    if (++tries > 20)
      return ESP_ERR_TIMEOUT;
    vTaskDelay(1);
  }

  uint8_t buf[13];
  id_to_regs(f->id & 0x1FFFFFFF, buf);               // 29 бит, EXIDE=1
  buf[4] = (f->dlc & 0x0F) | (f->rtr ? 0x40 : 0x00); // DLC + RTR
  memcpy(&buf[5], f->data, f->dlc);
  esp_err_t err = write_regs(dev, REG_TXB0SIDH, buf, 5 + f->dlc);
  if (err != ESP_OK)
    return err;

  uint8_t rts = CMD_RTS_TXB0;
  return xfer(dev, &rts, NULL, 1);
}

esp_err_t mcp2515_receive(mcp2515_t *dev, mcp2515_frame_t *f,
                          bool *is_extended) {
  uint8_t flags = read_reg(dev, REG_CANINTF);
  uint8_t cmd, clear;
  if (flags & CANINTF_RX0IF) {
    cmd = CMD_READ_RX0;
    clear = CANINTF_RX0IF;
  } else if (flags & CANINTF_RX1IF) {
    cmd = CMD_READ_RX1;
    clear = CANINTF_RX1IF;
  } else {
    return ESP_ERR_NOT_FOUND;
  }

  // cmd + SIDH SIDL EID8 EID0 DLC + 8 данных
  uint8_t tx[14] = {cmd};
  uint8_t rx[14] = {};
  esp_err_t err = xfer(dev, tx, rx, sizeof(tx));
  if (err != ESP_OK)
    return err;

  bool ext;
  f->id = regs_to_id(&rx[1], &ext);
  f->rtr = (rx[5] & 0x40) != 0;
  f->dlc = rx[5] & 0x0F;
  if (f->dlc > 8)
    f->dlc = 8;
  memcpy(f->data, &rx[6], f->dlc);
  if (is_extended)
    *is_extended = ext;

  // Команда READ RX BUFFER сама сбрасывает флаг; bit-modify для надёжности
  bit_modify(dev, REG_CANINTF, clear, 0x00);
  return ESP_OK;
}
