# Adds `pio run -e can_test -t canresult`: reads the CAN test result that src/can_test.cpp
# stores in EEPROM, through the ISP programmer, and prints it.

import os
import subprocess
import sys

Import("env")

MAGIC = 0xC4

XCVR_TEXT = {
    0: ("SKIPPED", "not run because the loopback test failed"),
    1: ("PASS", "frame was ACKed by another node on the bus"),
    2: ("PASS", "TJA1051 drives the bus and reads it back; no ACK because "
                "nothing else is connected (expected)"),
    3: ("FAIL", "bus-off from bit errors: check TXCAN->TXD (U3.1-U4.1), "
                "RXD->RXCAN (U4.4-U3.2), U4 5V/GND, and CANH/CANL not shorted"),
    4: ("FAIL", "never got to transmit: bus or RXCAN (U3.2) stuck dominant/low"),
    5: ("FAIL", "unexpected state, see raw registers below"),
}


def pass_fail(ok):
    return "PASS" if ok else "FAIL"


def decode(data):
    data = data + b"\xff" * (8 - len(data))
    magic, flags, xcvr, canstat, tec, rec, eflg, txb0ctrl = data[:8]

    if magic != MAGIC:
        print("No result in EEPROM: the test firmware has not run (or crashed "
              "before saving). Upload it and power the board first.")
        return

    print("SR V3.0 CAN test result")
    print("  SPI to MCP2515 .... %s" % pass_fail(flags & 0x01))
    if not flags & 0x01:
        if canstat == 0xFF:
            hint = "MISO reads 0xFF: MCP2515 not answering (CS on PB1, 5V, SCK/MOSI)"
        elif canstat == 0x00:
            hint = "MISO stuck low"
        else:
            hint = "unexpected value, check the 20 MHz crystal Y2 and SPI wiring"
        print("      CANSTAT after reset = 0x%02X (expected 0x80): %s" % (canstat, hint))
    print("  Loopback .......... %s" % pass_fail(flags & 0x02))
    if flags & 0x01 and not flags & 0x02:
        print("      SPI works but the CAN engine does not: check 20 MHz crystal "
              "Y2 and its 12 pF caps")
    status, text = XCVR_TEXT.get(xcvr, XCVR_TEXT[5])
    print("  Transceiver ....... %s - %s" % (status, text))
    print("  Normal mode ....... %s" % pass_fail(flags & 0x04))
    print("  Raw: TEC=%d REC=%d EFLG=0x%02X TXB0CTRL=0x%02X"
          % (tec, rec, eflg, txb0ctrl))


def read_result(target, source, env):
    out_file = os.path.join(env.subst("$BUILD_DIR"), "can_result.bin")
    if os.path.exists(out_file):
        os.remove(out_file)

    # Same programmer settings as upload (upload_flags carries -c/-P), but
    # never pass -e (chip erase)
    flags = [f for f in " ".join(env.get("UPLOAD_FLAGS", [])).split() if f != "-e"]
    avrdude_dir = env.PioPlatform().get_package_dir("tool-avrdude")
    cmd = [
        os.path.join(avrdude_dir, "avrdude"),
        "-p", env.subst("$BOARD_MCU"),
        "-C", os.path.join(avrdude_dir, "avrdude.conf"),
        *flags,
        "-q", "-q",
        "-U", "eeprom:r:%s:r" % out_file,
    ]
    if subprocess.call(cmd) != 0:
        sys.stderr.write("avrdude failed to read the EEPROM\n")
        return 1

    with open(out_file, "rb") as f:
        decode(f.read(8))
    return 0


env.AddCustomTarget(
    name="canresult",
    dependencies=None,
    actions=[read_result],
    title="Read CAN test result",
    description="Read the CAN self-test result from EEPROM via the ISP programmer",
)
