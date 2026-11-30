// Minimal MCP2515 driver for SR V3.0
// U3 MCP2515 @ 20 MHz (Y2), SPI with CS = PB1 (D9), INT not connected -> polled

#pragma once

#include <Arduino.h>

#ifndef CAN_BITRATE_KBPS
#define CAN_BITRATE_KBPS 500 // 1000, 500, 250 or 125
#endif

static const uint8_t PIN_CAN_CS = 9; // PB1

// Registers
#define REG_CANSTAT     0x0E
#define REG_CANCTRL     0x0F
#define REG_TEC         0x1C
#define REG_REC         0x1D
#define REG_CNF3        0x28
#define REG_CNF2        0x29
#define REG_CNF1        0x2A
#define REG_CANINTE     0x2B
#define REG_CANINTF     0x2C
#define REG_EFLG        0x2D
#define REG_TXB0CTRL    0x30
#define REG_TXB1CTRL    0x40
#define REG_RXB0CTRL    0x60
#define REG_RXB1CTRL    0x70

// CANCTRL / CANSTAT operating modes (bits 7:5)
#define MODE_NORMAL     0x00
#define MODE_LOOPBACK   0x40
#define MODE_CONFIG     0x80
#define MODE_MASK       0xE0

// CANINTF bits
#define INTF_RX0IF      0x01
#define INTF_RX1IF      0x02

// EFLG bits
#define EFLG_TXBO       0x20
#define EFLG_TXEP       0x10

// TXBnCTRL bits
#define TXB_TXREQ       0x08

struct CanFrame {
  uint16_t id; // 11-bit standard ID
  uint8_t dlc;
  uint8_t data[8];
};

// Sets up the CS pin and SPI. Call once before anything else.
void mcpBegin();

void mcpReset();
uint8_t mcpRead(uint8_t reg);
void mcpReadMany(uint8_t reg, uint8_t *buf, uint8_t len);
void mcpWrite(uint8_t reg, uint8_t v);
void mcpWriteMany(uint8_t reg, const uint8_t *buf, uint8_t len);
void mcpBitModify(uint8_t reg, uint8_t mask, uint8_t v);

// Requests an operating mode and waits up to 50 ms for it
bool mcpSetMode(uint8_t mode);

// Resets the MCP2515 and sets bit timing and receive settings.
// Leaves it in configuration mode.
void mcpConfigure();

// Loads a frame into TX buffer n (0..2) and requests transmission.
// Returns false if the buffer is still busy with a previous frame.
bool mcpSend(uint8_t n, const CanFrame &f);

// Reads a frame from whichever RX buffer has one. Returns false if none.
bool mcpReceive(CanFrame &f);
