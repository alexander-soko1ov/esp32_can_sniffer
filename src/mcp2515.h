#pragma once

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_err.h"
#include <stdbool.h>
#include <stdint.h>

// Частота кварца модуля MCP2515: 8 или 16 МГц
#define MCP2515_OSC_8MHZ 8
#define MCP2515_OSC_16MHZ 16

// Кадр CAN. Всегда расширенный (29-битный) идентификатор.
typedef struct {
  uint32_t id; // 29 бит
  uint8_t dlc; // 0..8
  bool rtr;    // удалённый кадр
  uint8_t data[8];
} mcp2515_frame_t;

typedef struct {
  spi_device_handle_t spi;
  gpio_num_t cs;
  gpio_num_t intr;
} mcp2515_t;

// Добавляет устройство на уже инициализированную шину SPI и сбрасывает чип.
esp_err_t mcp2515_init(mcp2515_t *dev, spi_host_device_t host, gpio_num_t cs,
                       gpio_num_t intr);

// Скорость по индексу SLCAN: 0=10k 1=20k 2=50k 3=100k 4=125k 5=250k 6=500k
// 7=800k 8=1M. ESP_ERR_NOT_SUPPORTED, если недоступна для данного кварца.
// Чип должен быть в режиме конфигурации.
esp_err_t mcp2515_set_bitrate(mcp2515_t *dev, int osc_mhz, int slcan_idx);

// Режимы работы
esp_err_t mcp2515_set_normal(mcp2515_t *dev);
esp_err_t mcp2515_set_config(mcp2515_t *dev);

// Приём только расширенных (29 бит) кадров: маска/фильтры для EXIDE
esp_err_t mcp2515_accept_extended_only(mcp2515_t *dev);

// Чтение регистра (для диагностики)
uint8_t mcp2515_read_reg(mcp2515_t *dev, uint8_t reg);

// true, если ножка INT в низком уровне (есть принятый кадр)
bool mcp2515_irq_pending(const mcp2515_t *dev);

// Отправка расширенного кадра (29 бит). ESP_OK или ESP_ERR_TIMEOUT.
esp_err_t mcp2515_send(mcp2515_t *dev, const mcp2515_frame_t *frame);

// Время (мкс, esp_timer) последней SPI-транзакции - для светодиода
int64_t mcp2515_last_spi_us(void);

// Чтение кадра из RXB0/RXB1. ESP_ERR_NOT_FOUND, если буферы пусты.
esp_err_t mcp2515_receive(mcp2515_t *dev, mcp2515_frame_t *frame,
                          bool *is_extended);
