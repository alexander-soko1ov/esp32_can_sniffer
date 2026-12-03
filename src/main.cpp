//------------------------------------------------------------
//   Dual MCP2515 + Dual SLCAN (ESP-IDF, только 29-битные ID)
//   UART0 (USB) <---SLCAN---> CAN1 (MCP2515 #1)
//   UART1       <---SLCAN---> CAN2 (MCP2515 #2)
//------------------------------------------------------------

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "mcp2515.h"

// Частота кварца модулей MCP2515 (в исходном коде был MCP_8MHZ)
#define MCP_OSC_MHZ MCP2515_OSC_8MHZ

// SPI (VSPI)
#define PIN_SCK 18
#define PIN_MISO 19
#define PIN_MOSI 23

#define CAN1_CS GPIO_NUM_5
#define CAN1_INT GPIO_NUM_34
#define CAN2_CS GPIO_NUM_21
#define CAN2_INT GPIO_NUM_35

// UART
#define USB_UART UART_NUM_0
#define SER1_UART UART_NUM_1
#define SERIAL1_RX 16
#define SERIAL1_TX 17
#define UART_BAUD 115200
#define UART_RX_BUF 2048
#define UART_TX_BUF 2048

#define SLCAN_MAX_LEN 40
#define FILTERED_ID 0x3FFB20DBUL

typedef struct {
  mcp2515_t can;
  uart_port_t uart;
  char line[SLCAN_MAX_LEN];
  size_t len;
} channel_t;

static channel_t ch1 = {};
static channel_t ch2 = {};

// ============================================================
//          Разбор hex
// ============================================================
static bool parse_hex(const char *s, int n, uint32_t *out) {
  uint32_t v = 0;
  for (int i = 0; i < n; i++) {
    char c = s[i];
    uint8_t d;
    if (c >= '0' && c <= '9')
      d = c - '0';
    else if (c >= 'A' && c <= 'F')
      d = c - 'A' + 10;
    else if (c >= 'a' && c <= 'f')
      d = c - 'a' + 10;
    else
      return false;
    v = (v << 4) | d;
  }
  *out = v;
  return true;
}

// ============================================================
//   SLCAN (T/R, 29 бит) -> MCP2515
//   Кадры с 11-битным ID (t/r) не отправляются.
// ============================================================
static bool send_slcan_to_mcp2515(const char *cmd, size_t len, mcp2515_t *can) {
  if (len < 10)
    return false;
  char type = cmd[0];
  if (type != 'T' && type != 'R')
    return false;

  uint32_t id;
  if (!parse_hex(&cmd[1], 8, &id))
    return false;
  if (cmd[9] < '0' || cmd[9] > '8')
    return false;

  mcp2515_frame_t f = {};
  f.id = id & 0x1FFFFFFF;
  f.dlc = cmd[9] - '0';
  f.rtr = (type == 'R');

  if (!f.rtr) {
    if (len < (size_t)(10 + f.dlc * 2))
      return false;
    for (int i = 0; i < f.dlc; i++) {
      uint32_t b;
      if (!parse_hex(&cmd[10 + i * 2], 2, &b))
        return false;
      f.data[i] = (uint8_t)b;
    }
  }
  return mcp2515_send(can, &f) == ESP_OK;
}

// Обработка одной строки SLCAN (без завершающего \r)
static void handle_slcan_line(channel_t *ch) {
  if (ch->len < 1)
    return;
  char c = ch->line[0];
  if (c == 'T' || c == 'R') {
    send_slcan_to_mcp2515(ch->line, ch->len, &ch->can);
  }
  // O, C, Sx принимаются и игнорируются (как в исходном коде)
}

// ============================================================
//   MCP2515 -> SLCAN
// ============================================================
static void send_mcp2515_to_slcan(channel_t *ch) {
  mcp2515_frame_t f;
  bool ext = false;
  if (mcp2515_receive(&ch->can, &f, &ext) != ESP_OK)
    return;
  if (!ext)
    return; // только 29-битные
  if (f.id == FILTERED_ID)
    return; // как в исходнике

  char out[40];
  int n = snprintf(out, sizeof(out), "%c%08lX%u", f.rtr ? 'R' : 'T',
                   (unsigned long)f.id, (unsigned)f.dlc);
  if (!f.rtr) {
    for (int i = 0; i < f.dlc; i++) {
      n += snprintf(out + n, sizeof(out) - n, "%02X", f.data[i]);
    }
  }
  out[n++] = '\r';
  uart_write_bytes(ch->uart, out, n);
}

// ============================================================
//   UART -> строки SLCAN
// ============================================================
static void poll_uart(channel_t *ch) {
  uint8_t buf[64];
  int n;
  while ((n = uart_read_bytes(ch->uart, buf, sizeof(buf), 0)) > 0) {
    for (int i = 0; i < n; i++) {
      char c = (char)buf[i];
      if (c == '\r') {
        handle_slcan_line(ch);
        ch->len = 0;
      } else if (ch->len < SLCAN_MAX_LEN - 1) {
        ch->line[ch->len++] = c;
      } else {
        ch->len = 0; // переполнение — сброс строки
      }
    }
  }
}

// ============================================================
//   Инициализация
// ============================================================
static void uart_setup(uart_port_t port, int tx, int rx) {
  uart_config_t cfg = {};
  cfg.baud_rate = UART_BAUD;
  cfg.data_bits = UART_DATA_8_BITS;
  cfg.parity = UART_PARITY_DISABLE;
  cfg.stop_bits = UART_STOP_BITS_1;
  cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
  cfg.source_clk = UART_SCLK_DEFAULT;
  uart_param_config(port, &cfg);
  uart_set_pin(port, tx, rx, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
  uart_driver_install(port, UART_RX_BUF, UART_TX_BUF, 0, NULL, 0);
}

static void can_setup(mcp2515_t *can, gpio_num_t cs, gpio_num_t intr) {
  mcp2515_init(can, SPI3_HOST, cs, intr);
  mcp2515_set_bitrate_500k(can, MCP_OSC_MHZ);
  mcp2515_accept_extended_only(can);
  mcp2515_set_normal(can);
}

extern "C" void app_main(void) {
  uart_setup(USB_UART, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
  uart_setup(SER1_UART, SERIAL1_TX, SERIAL1_RX);
  ch1.uart = USB_UART;
  ch2.uart = SER1_UART;

  spi_bus_config_t bus = {};
  bus.mosi_io_num = PIN_MOSI;
  bus.miso_io_num = PIN_MISO;
  bus.sclk_io_num = PIN_SCK;
  bus.quadwp_io_num = -1;
  bus.quadhd_io_num = -1;
  bus.max_transfer_sz = 32;
  spi_bus_initialize(SPI3_HOST, &bus, SPI_DMA_DISABLED);

  can_setup(&ch1.can, CAN1_CS, CAN1_INT);
  can_setup(&ch2.can, CAN2_CS, CAN2_INT);

  vTaskDelay(pdMS_TO_TICKS(200));

  while (true) {
    if (mcp2515_irq_pending(&ch1.can))
      send_mcp2515_to_slcan(&ch1);
    if (mcp2515_irq_pending(&ch2.can))
      send_mcp2515_to_slcan(&ch2);
    poll_uart(&ch1);
    poll_uart(&ch2);
    vTaskDelay(1);
  }
}
