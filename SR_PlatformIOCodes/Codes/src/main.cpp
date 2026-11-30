/*
 * SR V3.0 - Shutdown Circuit (SDC) monitor   (build: pio run -e sdc_monitor)
 *
 * Reads the 16 SDC inputs on J2 and reports them to the Central Processing
 * Unit (CPU) over CAN. When any monitored SDC input has no signal (0 V), the
 * status frame carries a SHUTDOWN request.
 *
 * Input path, same for every channel (from SR_V3.0.kicad_pcb):
 *   SDC_IN -> 1k, 10k pull-down, RC filter -> 40106 inverter -> opto -> MCU pin
 *   with 4.7k pull-up
 * so the MCU pin is HIGH while the SDC signal is present and LOW when it is
 * 0 V or the wire is broken.
 *
 * CAN frame SDC_STATUS_ID (5 bytes), sent every STATUS_PERIOD_MS and at once
 * whenever an input changes:
 *   [0] 1 = SHUTDOWN request, 0 = all monitored inputs have signal
 *   [1] SDC 1..8  signal bits (bit0 = SDC 1), 1 = signal present
 *   [2] SDC 9..16 signal bits (bit0 = SDC 9)
 *   [3] first input that lost its signal (1..16), 0 = none. Cleared when all
 *       monitored inputs are back.
 *   [4] alive counter, +1 every frame
 *
 * The CPU must also shut down if this frame stops arriving (board without
 * power, CAN fault, MCU hang), e.g. nothing received for 100 ms. A dead board
 * cannot send a shutdown request, so this timeout is the only way to see it.
 *
 * Timing assumes the 16 MHz crystal is selected (pio run -t fuses). On the
 * factory 1 MHz clock everything runs 16x slower.
 */

#include <Arduino.h>
#include <avr/wdt.h>

#include "mcp2515.h"

// ---------------------------------------------------------------- config

// Status frame to the CPU. Lower IDs win bus arbitration, so keep it low.
static const uint16_t SDC_STATUS_ID = 0x010;
static const uint16_t STATUS_PERIOD_MS = 20;

// SDC inputs that are actually wired, bit0 = SDC 1 ... bit15 = SDC 16.
// An unwired input reads "no signal" and would request shutdown forever.
static const uint16_t SDC_USED_MASK = 0xFFFF;

// Debounce in ms: an input must lose its signal for SDC_TRIP_MS to request
// shutdown, and have it back for SDC_CLEAR_MS to clear (fast trip, slow clear)
static const uint8_t SDC_TRIP_MS = 3;
static const uint8_t SDC_CLEAR_MS = 50;

static const uint16_t CAN_CHECK_PERIOD_MS = 100;

// ---------------------------------------------------------------- inputs

enum InputPort : uint8_t { IN_PORTC, IN_PORTD, IN_ADC };

struct SdcInput {
  InputPort port;
  uint8_t bit; // port bit, or analog pin for IN_ADC
};

// SDC n -> MCU pin (SDC_OUT_n in the schematic)
static const SdcInput SDC_INPUTS[16] = {
    {IN_PORTD, 5},  // SDC 1   PD5
    {IN_PORTD, 6},  // SDC 2   PD6
    {IN_PORTD, 7},  // SDC 3   PD7
    {IN_ADC, A6},   // SDC 4   ADC6 (analog-only pin)
    {IN_ADC, A7},   // SDC 5   ADC7 (analog-only pin)
    {IN_PORTC, 0},  // SDC 6   PC0
    {IN_PORTC, 1},  // SDC 7   PC1
    {IN_PORTC, 2},  // SDC 8   PC2
    {IN_PORTC, 3},  // SDC 9   PC3
    {IN_PORTC, 4},  // SDC 10  PC4
    {IN_PORTC, 5},  // SDC 11  PC5
    {IN_PORTD, 0},  // SDC 12  PD0 (RXD, so no Serial)
    {IN_PORTD, 1},  // SDC 13  PD1 (TXD, so no Serial)
    {IN_PORTD, 2},  // SDC 14  PD2
    {IN_PORTD, 3},  // SDC 15  PD3
    {IN_PORTD, 4},  // SDC 16  PD4
};

// Raw input state, bit n-1 set = SDC n has signal
static uint16_t readInputs() {
  uint8_t pc = PINC;
  uint8_t pd = PIND;

  uint16_t state = 0;
  for (uint8_t i = 0; i < 16; i++) {
    const SdcInput &in = SDC_INPUTS[i];
    bool high;
    switch (in.port) {
      case IN_PORTC: high = pc & _BV(in.bit); break;
      case IN_PORTD: high = pd & _BV(in.bit); break;
      default:       high = analogRead(in.bit) > 511; break; // mid-scale
    }
    if (high) state |= 1u << i;
  }
  return state;
}

// Debounced state, bit set = signal present. Starts as "no signal", so the
// board requests shutdown until every input has been stable for SDC_CLEAR_MS.
static uint16_t sdcState = 0;
static uint8_t sdcCount[16];
static uint8_t firstLost = 0; // 1..16, 0 = none

static bool shutdownRequested() {
  return (sdcState & SDC_USED_MASK) != SDC_USED_MASK;
}

// Called once per millisecond
static void debounceInputs(uint16_t raw) {
  for (uint8_t i = 0; i < 16; i++) {
    uint16_t mask = 1u << i;
    bool high = raw & mask;
    if (high == bool(sdcState & mask)) {
      sdcCount[i] = 0;
    } else if (++sdcCount[i] >= (high ? SDC_CLEAR_MS : SDC_TRIP_MS)) {
      sdcState ^= mask;
      sdcCount[i] = 0;
    }
  }
}

static void updateFirstLost(bool wasShutdown) {
  if (!shutdownRequested()) {
    firstLost = 0;
  } else if (!wasShutdown) {
    // Just went from all OK to shutdown: remember which input dropped
    uint16_t lost = ~sdcState & SDC_USED_MASK;
    for (uint8_t i = 0; i < 16; i++) {
      if (lost & (1u << i)) {
        firstLost = i + 1;
        break;
      }
    }
  }
}

// ---------------------------------------------------------------- CAN

static uint8_t aliveCounter = 0;

static void canStart() {
  mcpConfigure();
  mcpSetMode(MODE_NORMAL);
}

static bool sendStatus() {
  if (mcpRead(REG_TXB0CTRL) & TXB_TXREQ) {
    // Previous frame still waiting (bus busy or nobody ACKing): cancel it,
    // the new one carries the current state. Retried on the next pass.
    mcpBitModify(REG_TXB0CTRL, TXB_TXREQ, 0);
    return false;
  }

  CanFrame f = {};
  f.id = SDC_STATUS_ID;
  f.dlc = 5;
  f.data[0] = shutdownRequested() ? 1 : 0;
  f.data[1] = sdcState & 0xFF;
  f.data[2] = sdcState >> 8;
  f.data[3] = firstLost;
  f.data[4] = aliveCounter;
  if (!mcpSend(0, f)) return false;
  aliveCounter++;
  return true;
}

// ---------------------------------------------------------------- main

// After a watchdog reset the WDT stays enabled with a 15 ms timeout, so turn
// it off before the Arduino core starts up
void wdtOffAtBoot() __attribute__((naked, used, section(".init3")));
void wdtOffAtBoot() {
  MCUSR = 0;
  wdt_disable();
}

static uint32_t lastSampleMs = 0;
static uint32_t lastSendMs = 0;
static uint32_t lastCanCheckMs = 0;
static bool sendPending = true;

void setup() {
  // SDC inputs, no internal pull-ups (the board has 4.7k pull-ups)
  DDRC &= ~0x3F;
  PORTC &= ~0x3F;
  DDRD = 0x00;
  PORTD = 0x00;
  pinMode(8, INPUT_PULLUP); // PB0 is unconnected, don't leave it floating

  mcpBegin();
  delay(50); // let the MCP2515 power up
  canStart();

  // A hung MCU resets and the CPU sees the status frames stop meanwhile
  wdt_enable(WDTO_250MS);
}

void loop() {
  wdt_reset();
  uint32_t now = millis();

  if (now != lastSampleMs) {
    lastSampleMs = now;
    uint16_t before = sdcState;
    bool wasShutdown = shutdownRequested();
    debounceInputs(readInputs());
    updateFirstLost(wasShutdown);
    if (sdcState != before) sendPending = true;
  }

  if (now - lastSendMs >= STATUS_PERIOD_MS) sendPending = true;
  if (sendPending && sendStatus()) {
    sendPending = false;
    lastSendMs = now;
  }

  if (now - lastCanCheckMs >= CAN_CHECK_PERIOD_MS) {
    lastCanCheckMs = now;
    // Re-initialise if the MCP2515 left normal mode (e.g. reset by a glitch)
    if ((mcpRead(REG_CANSTAT) & MODE_MASK) != MODE_NORMAL) canStart();
  }
}
