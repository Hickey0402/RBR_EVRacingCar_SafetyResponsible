#include "mcp2515.h"

#include <SPI.h>

// MCP2515 is good for up to 10 MHz; 1 MHz is plenty for this traffic
static const SPISettings mcpSpi(1000000, MSBFIRST, SPI_MODE0);

// SPI instructions
#define MCP_RESET       0xC0
#define MCP_READ        0x03
#define MCP_WRITE       0x02
#define MCP_BITMOD      0x05

// Bit timing for a 20 MHz MCP2515 crystal.
// TQ = 2 * (BRP + 1) / 20 MHz
// 500k/250k/125k: 20 TQ = Sync 1 + Prop 7 + PS1 8 + PS2 4 -> 80 % sample point
// 1M:             10 TQ = Sync 1 + Prop 3 + PS1 3 + PS2 3 -> 70 % sample point
// CNF2 = BTLMODE | (PS1-1)<<3 | (Prop-1), CNF3 = PS2-1, SJW = 1
#if CAN_BITRATE_KBPS == 1000
#define CFG_CNF1 0x00
#define CFG_CNF2 0x92
#define CFG_CNF3 0x02
#elif CAN_BITRATE_KBPS == 500
#define CFG_CNF1 0x00
#define CFG_CNF2 0xBE
#define CFG_CNF3 0x03
#elif CAN_BITRATE_KBPS == 250
#define CFG_CNF1 0x01
#define CFG_CNF2 0xBE
#define CFG_CNF3 0x03
#elif CAN_BITRATE_KBPS == 125
#define CFG_CNF1 0x03
#define CFG_CNF2 0xBE
#define CFG_CNF3 0x03
#else
#error "Unsupported CAN_BITRATE_KBPS"
#endif

static void mcpSelect() {
  SPI.beginTransaction(mcpSpi);
  digitalWrite(PIN_CAN_CS, LOW);
}

static void mcpDeselect() {
  digitalWrite(PIN_CAN_CS, HIGH);
  SPI.endTransaction();
}

void mcpBegin() {
  pinMode(PIN_CAN_CS, OUTPUT);
  digitalWrite(PIN_CAN_CS, HIGH);
  SPI.begin(); // also makes PB2 (SS, unconnected) an output, required for SPI master
}

void mcpReset() {
  mcpSelect();
  SPI.transfer(MCP_RESET);
  mcpDeselect();
  delay(10); // oscillator start-up
}

uint8_t mcpRead(uint8_t reg) {
  mcpSelect();
  SPI.transfer(MCP_READ);
  SPI.transfer(reg);
  uint8_t v = SPI.transfer(0x00);
  mcpDeselect();
  return v;
}

void mcpReadMany(uint8_t reg, uint8_t *buf, uint8_t len) {
  mcpSelect();
  SPI.transfer(MCP_READ);
  SPI.transfer(reg);
  for (uint8_t i = 0; i < len; i++) buf[i] = SPI.transfer(0x00);
  mcpDeselect();
}

void mcpWrite(uint8_t reg, uint8_t v) {
  mcpSelect();
  SPI.transfer(MCP_WRITE);
  SPI.transfer(reg);
  SPI.transfer(v);
  mcpDeselect();
}

void mcpWriteMany(uint8_t reg, const uint8_t *buf, uint8_t len) {
  mcpSelect();
  SPI.transfer(MCP_WRITE);
  SPI.transfer(reg);
  for (uint8_t i = 0; i < len; i++) SPI.transfer(buf[i]);
  mcpDeselect();
}

void mcpBitModify(uint8_t reg, uint8_t mask, uint8_t v) {
  mcpSelect();
  SPI.transfer(MCP_BITMOD);
  SPI.transfer(reg);
  SPI.transfer(mask);
  SPI.transfer(v);
  mcpDeselect();
}

bool mcpSetMode(uint8_t mode) {
  // CLKOUT disabled (CLKEN = 0), one-shot off
  mcpWrite(REG_CANCTRL, mode);
  uint32_t t0 = millis();
  while (millis() - t0 < 50) {
    if ((mcpRead(REG_CANSTAT) & MODE_MASK) == mode) return true;
  }
  return false;
}

void mcpConfigure() {
  mcpReset();
  mcpWrite(REG_CNF1, CFG_CNF1);
  mcpWrite(REG_CNF2, CFG_CNF2);
  mcpWrite(REG_CNF3, CFG_CNF3);
  mcpWrite(REG_CANINTE, 0x00); // INT pin not connected, we poll
  mcpWrite(REG_CANINTF, 0x00);
  // Receive any message, filters off, RXB0 rolls over into RXB1
  mcpWrite(REG_RXB0CTRL, 0x64);
  mcpWrite(REG_RXB1CTRL, 0x60);
}

bool mcpSend(uint8_t n, const CanFrame &f) {
  uint8_t ctrl = REG_TXB0CTRL + n * 0x10;
  if (mcpRead(ctrl) & TXB_TXREQ) return false;

  uint8_t buf[13];
  buf[0] = f.id >> 3;          // SIDH
  buf[1] = (f.id & 0x07) << 5; // SIDL, standard frame
  buf[2] = 0;                  // EID8
  buf[3] = 0;                  // EID0
  buf[4] = f.dlc & 0x0F;       // DLC, data frame
  memcpy(&buf[5], f.data, 8);
  mcpWriteMany(ctrl + 1, buf, 13);
  mcpBitModify(ctrl, TXB_TXREQ, TXB_TXREQ);
  return true;
}

bool mcpReceive(CanFrame &f) {
  uint8_t intf = mcpRead(REG_CANINTF);
  uint8_t base, flag;
  if (intf & INTF_RX0IF) {
    base = REG_RXB0CTRL;
    flag = INTF_RX0IF;
  } else if (intf & INTF_RX1IF) {
    base = REG_RXB1CTRL;
    flag = INTF_RX1IF;
  } else {
    return false;
  }

  uint8_t buf[13];
  mcpReadMany(base + 1, buf, 13);
  f.id = ((uint16_t)buf[0] << 3) | (buf[1] >> 5);
  f.dlc = buf[4] & 0x0F;
  if (f.dlc > 8) f.dlc = 8;
  memcpy(f.data, &buf[5], 8);
  mcpBitModify(REG_CANINTF, flag, 0);
  return true;
}
