#ifndef IIC_MANAGER_H
#define IIC_MANAGER_H

#include <Arduino.h>
#include <arc_bus.h>
#include <led_manager.h>

// Application commands (library commands are 0x01 to 0x06)
#define CMD_SCAN_MODULES 0x07
#define CMD_SYNC_PSA 0x08
#define CMD_LED_GREEN 0x10
#define CMD_LED_RED 0x11
#define CMD_LED_BLUE 0x12

// Typed constants so begin() picks the right overload
static const uint8_t DOWN_SDA = 0;
static const uint8_t DOWN_SCL = 1;
static const int8_t PIN_ALERT_DOWN = 2;
static const uint8_t UP_SDA = 14;
static const uint8_t UP_SCL = 15;
static const int8_t PIN_ALERT_UP = 28;
static const uint32_t I2C_FREQ = 100000;

#define TINY_ADDR_START 0x20
#define TINY_ADDR_END 0x47
#define MAX_TINY_PER_DRAWER 8
#define ALERT_DEBOUNCE_MS 20
#define WAIT_FOR_ESP32_MS 250
#define PROBE_GAP_MS 5

#define EE_UDID_OFFSET 0
#define PROTOCOL_VERSION 0x0001
#define DEVICE_TYPE_RP2040 0x2040
#define CAPABILITIES 0x03

#define TINY_ENTRY_SIZE (1 + ARC_UDID_SIZE)
#define REPLY_LEN (1 + MAX_TINY_PER_DRAWER * TINY_ENTRY_SIZE)

#define FRAME_MAX 16
#define QUEUE_LEN 16

static ARCBus downBus(&Wire);
static ARCBus upBus(&Wire1);

// Scan reply, always full length: [count][addr udid 9] x 8, padded with 0xFF
static uint8_t replyBuf[REPLY_LEN];


void iic_init();
void iic_update();
void iic_writeUDID(uint32_t serialNumber); // first flash only

bool iic_isResolved();
uint8_t iic_getAddr();
uint8_t iic_getTinyCount();
uint8_t iic_getTinyAddr(uint8_t idx);

#endif