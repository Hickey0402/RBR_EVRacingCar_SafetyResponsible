/*
 * SR V3.0 - CAN bus bring-up test   (build: pio run -e can_test)
 *
 * Hardware (from SR_V3.0.kicad_pcb):
 *   U1 ATmega328P @ 16 MHz (Y1)
 *   U3 MCP2515 @ 20 MHz (Y2), SPI: SCK/MOSI/MISO, CS = PB1 (D9), INT not connected
 *   U4 TJA1051T, S pin tied to GND (always normal mode)
 *   R9 120R termination on board, bus on J2 pin 5 (CANH) / pin 4 (CANL)
 *
 * PD0/PD1 (RX/TX) are used as opto inputs, so there is no serial debug.
 * Results are saved to EEPROM (read them with `pio run -e can_test -t canresult`
 * through the ISP programmer) and also sent over CAN.
 *
 * Test sequence:
 *   1. SPI test     - reset MCP2515, check it enters config mode, write/read back
 *                     test patterns into CNF1/CNF2/CNF3.
 *   2. Loopback     - send a frame in internal loopback mode and receive it.
 *                     Proves SPI, MCP2515 and its 20 MHz oscillator work.
 *   3. Transceiver  - send one real frame through the TJA1051. The MCP2515 reads
 *                     every bit back from the bus, so with nothing else connected:
 *                       - working TX/RX path: only ACK errors, TEC stops at 128
 *                         (error passive), never bus-off
 *                       - broken TX/RX path or CANH/CANL shorted: bit errors,
 *                         TEC runs past 255 -> bus-off
 *                     If another node is connected, the frame simply gets ACKed.
 *   4. Normal mode  - stays on the bus at CAN_BITRATE and:
 *                       - sends a status frame (ID 0x100) every 500 ms
 *                       - echoes every received frame back on ID 0x101
 *
 * Status frame 0x100 (8 bytes):
 *   [0] result flags: bit0 = SPI OK, bit1 = loopback OK, bit2 = normal mode OK,
 *                     bit3 = transceiver OK
 *   [1] CANSTAT
 *   [2] TEC  (transmit error counter)
 *   [3] REC  (receive error counter)
 *   [4] EFLG (error flags)
 *   [5] frame counter (increments every status frame)
 *   [6] received frames count, high byte
 *   [7] received frames count, low byte
 *
 * With a USB-CAN adapter (500 kbit/s) on J2 pins 4/5 + GND you should see
 * 0x100 every 500 ms with byte0 = 0x0F. Send any frame and it comes back on
 * 0x101 with the same data.
 */

#include <Arduino.h>
#include <EEPROM.h>

#include "mcp2515.h"

// ---------------------------------------------------------------- config

static const uint16_t STATUS_ID = 0x100;
static const uint16_t ECHO_ID = 0x101;
static const uint16_t LOOPBACK_ID = 0x7A5;
static const uint16_t STATUS_PERIOD_MS = 500;
static const uint16_t TX_TIMEOUT_MS = 100;

// ---------------------------------------------------------------- tests

// Result layout in EEPROM, decoded by read_can_result.py
#define EE_MAGIC        0xC4
enum {
  EE_ADDR_MAGIC,
  EE_ADDR_FLAGS,
  EE_ADDR_XCVR,
  EE_ADDR_CANSTAT,
  EE_ADDR_TEC,
  EE_ADDR_REC,
  EE_ADDR_EFLG,
  EE_ADDR_TXB0CTRL,
};

enum XcvrResult : uint8_t {
  XCVR_NOT_RUN,   // loopback failed, so the result would be meaningless
  XCVR_ACKED,     // another node acknowledged the frame
  XCVR_NO_ACK,    // alone on the bus, TX/RX path works
  XCVR_BUS_OFF,   // bit errors: TX/RX path broken or bus shorted
  XCVR_STUCK,     // never transmitted: bus / RXCAN stuck dominant
  XCVR_UNKNOWN,
};

static uint8_t resetCanstat = 0;

struct XcvrStatus {
  uint8_t result, tec, rec, eflg, txb0ctrl;
};

static bool testSpi() {
  mcpReset();

  // After reset the MCP2515 must be in configuration mode.
  // 0xFF here usually means nothing drives MISO, 0x00 means it is stuck low.
  resetCanstat = mcpRead(REG_CANSTAT);
  if ((resetCanstat & MODE_MASK) != MODE_CONFIG) return false;

  // CNF registers are only writable in config mode: good scratch registers.
  // CNF3 bits 5:3 are unimplemented and read back as 0, so mask them.
  static const uint8_t patterns[] = {0x55, 0xAA, 0x00, 0xFF};
  for (uint8_t p : patterns) {
    mcpWrite(REG_CNF1, p);
    mcpWrite(REG_CNF2, p);
    mcpWrite(REG_CNF3, p);
    if (mcpRead(REG_CNF1) != p) return false;
    if (mcpRead(REG_CNF2) != p) return false;
    if (mcpRead(REG_CNF3) != (p & 0xC7)) return false;
  }
  return true;
}

static bool testLoopback() {
  if (!mcpSetMode(MODE_LOOPBACK)) return false;

  CanFrame tx = {LOOPBACK_ID, 8, {0xDE, 0xAD, 0xBE, 0xEF, 0x01, 0x23, 0x45, 0x67}};
  if (!mcpSend(0, tx)) return false;

  CanFrame rx;
  uint32_t t0 = millis();
  while (millis() - t0 < 50) {
    if (mcpReceive(rx)) {
      return rx.id == tx.id && rx.dlc == tx.dlc &&
             memcmp(rx.data, tx.data, 8) == 0;
    }
  }
  return false;
}

static XcvrStatus testTransceiver() {
  XcvrStatus s = {XCVR_UNKNOWN, 0, 0, 0, 0};
  if (!mcpSetMode(MODE_NORMAL)) return s;

  CanFrame tx = {LOOPBACK_ID, 8, {0xDE, 0xAD, 0xBE, 0xEF, 0x01, 0x23, 0x45, 0x67}};
  mcpSend(0, tx);
  delay(100); // an unacked frame reaches error passive / bus-off within a few ms

  s.txb0ctrl = mcpRead(REG_TXB0CTRL);
  s.tec = mcpRead(REG_TEC);
  s.rec = mcpRead(REG_REC);
  s.eflg = mcpRead(REG_EFLG);

  if (s.eflg & EFLG_TXBO) {
    s.result = XCVR_BUS_OFF;
  } else if (!(s.txb0ctrl & TXB_TXREQ)) {
    s.result = XCVR_ACKED;
  } else if (s.tec >= 128 && (s.eflg & EFLG_TXEP)) {
    s.result = XCVR_NO_ACK;
  } else if (s.tec == 0) {
    s.result = XCVR_STUCK;
  }
  return s;
}

static void saveResults(uint8_t flags, const XcvrStatus &x) {
  // update() only writes bytes that changed, to spare the EEPROM
  EEPROM.update(EE_ADDR_MAGIC, EE_MAGIC);
  EEPROM.update(EE_ADDR_FLAGS, flags);
  EEPROM.update(EE_ADDR_XCVR, x.result);
  EEPROM.update(EE_ADDR_CANSTAT, resetCanstat);
  EEPROM.update(EE_ADDR_TEC, x.tec);
  EEPROM.update(EE_ADDR_REC, x.rec);
  EEPROM.update(EE_ADDR_EFLG, x.eflg);
  EEPROM.update(EE_ADDR_TXB0CTRL, x.txb0ctrl);
}

// ---------------------------------------------------------------- main

static uint8_t resultFlags = 0;
static uint16_t rxCount = 0;
static uint8_t frameCounter = 0;
static uint32_t lastStatus = 0;
static uint32_t statusQueuedAt = 0;
static uint32_t echoQueuedAt = 0;

// Drop a frame nobody has acknowledged, so the next one carries fresh data
static void abortIfStale(uint8_t n, uint32_t queuedAt) {
  uint8_t ctrl = REG_TXB0CTRL + n * 0x10;
  if ((mcpRead(ctrl) & TXB_TXREQ) && millis() - queuedAt > TX_TIMEOUT_MS) {
    mcpBitModify(ctrl, TXB_TXREQ, 0);
  }
}

void setup() {
  mcpBegin();
  delay(50); // let the MCP2515 power up

  if (testSpi()) resultFlags |= 0x01;

  mcpConfigure();
  if (testLoopback()) resultFlags |= 0x02;

  XcvrStatus xcvr = {XCVR_NOT_RUN, 0, 0, 0, 0};
  if (resultFlags & 0x02) {
    mcpConfigure();
    xcvr = testTransceiver();
    if (xcvr.result == XCVR_ACKED || xcvr.result == XCVR_NO_ACK) resultFlags |= 0x08;
  }

  // Back to a clean state (reset also clears bus-off), then go on the bus
  mcpConfigure();
  if (mcpSetMode(MODE_NORMAL)) resultFlags |= 0x04;

  saveResults(resultFlags, xcvr);
}

void loop() {
  uint32_t now = millis();

  CanFrame rx;
  while (mcpReceive(rx)) {
    rxCount++;
    CanFrame echo = rx;
    echo.id = ECHO_ID;
    abortIfStale(1, echoQueuedAt);
    if (mcpSend(1, echo)) echoQueuedAt = millis();
  }

  if (now - lastStatus >= STATUS_PERIOD_MS) {
    lastStatus = now;
    abortIfStale(0, statusQueuedAt);

    CanFrame st;
    st.id = STATUS_ID;
    st.dlc = 8;
    st.data[0] = resultFlags;
    st.data[1] = mcpRead(REG_CANSTAT);
    st.data[2] = mcpRead(REG_TEC);
    st.data[3] = mcpRead(REG_REC);
    st.data[4] = mcpRead(REG_EFLG);
    st.data[5] = frameCounter++;
    st.data[6] = rxCount >> 8;
    st.data[7] = rxCount & 0xFF;
    if (mcpSend(0, st)) statusQueuedAt = now;
  }
}
