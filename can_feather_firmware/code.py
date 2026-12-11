# Serial/UDP <-> CAN bridge for Hitec MDB916 CAN servos, with INA260 current
# sensing and stall protection.
# Board: Adafruit Feather RP2040 CAN (MCP2515 controller)
#
# Protocol: Hitec "CAN 2.0A/2.0B Servo Control Protocol", Custom Packet Format.
#   'W' write, 2 registers (8 data bytes):
#     ['W', servo_id, addrA, dataA_lo, dataA_hi, addrB, dataB_lo, dataB_hi]
#   'R' read, 2 registers (4 data bytes):  ['R', servo_id, addrA, addrB]
#     reply 'V':  ['V', servo_id, addrA, A_lo, A_hi, addrB, B_lo, B_hi]
#
# The Feather also sends its own 'v' frames to the host for the INA260 reading
# of each servo: ['v', servo_id, REG_FEATHER_CURRENT, mA_lo, mA_hi] (signed mA).
#
# Everything runs as cooperative asyncio tasks (see main()). CircuitPython has
# no user interrupt handlers: each INA260 ALERT pin is watched by `keypad`,
# which scans in the background and queues an event when the pin goes low.
import struct
import time

import asyncio
import usb_cdc
import board
import keypad
import os
from digitalio import DigitalInOut
from adafruit_mcp2515 import MCP2515 as CAN
from adafruit_mcp2515.canio import Message
from adafruit_ina260 import INA260, AveragingCount


# ---- Configuration (settings.toml) -----------------------------------------
# settings.toml only holds ints and strings, so fractional values are stored
# as strings and parsed here.
def _getenv_float(name, default):
    return float(os.getenv(name, default))


EXTENDED = True        # CAN/PROTOCOL = CAN 2.0B (29-bit ID)
BAUDRATE = int(os.getenv('BAUD_RATE', 1_000_000))   # CAN/BAUDRATE
# Stream frequency set to the servo. Data will be fed back at this rate.
# The Feather's own current frames are sent at the same rate.
STREAM_FREQUENCY = int(os.getenv('STREAM_FREQUENCY', 10))
# seconds between serial input checks (read is non-blocking)
INPUT_COMMAND_FREQUENCY = _getenv_float('INPUT_COMMAND_FREQUENCY', "0.01")
# cap on CAN frames forwarded per pass, so other tasks are never starved
MAX_FRAMES_PER_PASS = int(os.getenv('MAX_FRAMES_PER_PASS', 8))
STALL_CURRENT = _getenv_float('STALL_CURRENT', "3")  # amperes
# Emergency mode written to REG_POWER_CONFIG bits 10:9 on a stall:
# 1 = free (no torque), 2 = hold, 3 = speed down
STALL_EMG_MODE = int(os.getenv('STALL_EMG_MODE', 1))
# INA260 samples averaged per reading: 1, 4, 16, 64, 128, 256, 512 or 1024.
# The ALERT compares the averaged value, so more averaging ignores shorter
# spikes (e.g. motor inrush). Each reading takes about 2.2 ms x this count.
INA_AVERAGING = int(os.getenv('INA_AVERAGING', 4))
# After a stall, release the E-stop once the current has stayed below
# STALL_CURRENT for STALL_RELEASE_DELAY seconds. With 0, the host must release
# it by writing 0 to REG_POWER_CONFIG.
STALL_AUTO_RELEASE = int(os.getenv('STALL_AUTO_RELEASE', 1))
STALL_RELEASE_DELAY = _getenv_float('STALL_RELEASE_DELAY', "1.0")

# One entry per servo, numbered from 1 in settings.toml (SERVO_ID_1, ...).
# Each servo has its own INA260 (I2C address) and ALERT pin.
NUM_SERVOS = int(os.getenv('NUM_SERVOS', 0))
SERVOS = []
for _i in range(1, NUM_SERVOS + 1):
    SERVOS.append({
        "sid": int(os.getenv(f'SERVO_ID_{_i}', 0)),
        "can_id": int(os.getenv(f'SERVO_CAN_ID_{_i}', 0)),
        "zero": int(os.getenv(f'SERVO_ZERO_{_i}', 0)),
        "ina_addr": int(os.getenv(f'INA_ADDR_{_i}', 0x40)),
        "alert_pin": str(os.getenv(f'INA_ALERT_PIN_{_i}', "")),
    })
if not SERVOS:
    raise RuntimeError("NUM_SERVOS is 0 or missing in settings.toml")

# servo ID (byte 1 of payload, 0 = broadcast) -> CAN arbitration ID
SERVO_CAN_IDS = {s["sid"]: s["can_id"] for s in SERVOS}
SERVO_ZERO_POS = {s["sid"]: s["zero"] for s in SERVOS}

# ---- Servo registers -------------------------------------------------------
REG_POSITION = 0x0C      # current position, 0..16383 (4096 = 90 deg)
REG_TURN_COUNT = 0x18    # accumulated turns
REG_POSITION_NEW = 0x1E  # target position, 0..16383
REG_TURN_NEW = 0x24      # target turns, -32760..32760 (Multi-Turn mode only)
REG_RUN_MODE = 0x44      # current run mode. 0 ... 3, needs resetting after changing
REG_SAVE_CHANGES = 0x70  # write 0xFFFF to this before shutdown to save the changes
# E-stop on bits 10-9 (0=normal, 1=free, 2=hold, 3=speed down), software reset
# on bit 0, other bits reserved (keep 0). Write 0 to release an E-stop
# (set_emg_mode(servo, 0)).
REG_POWER_CONFIG = 0x46
REG_STREAM_MODE = 0x30   # Enable stream mode. 0 = OFF, 1 = ON
# Stream interval. 1-10,000/us. 10,001 - 11,000 (val - 10,000)/Hz
REG_STREAM_TIME = 0x2E
REG_STREAM_ADDR_0 = 0xE2  # Addresses 1,2 to feed in stream.
REG_STREAM_ADDR_1 = 0xE4  # Addresses 3,4 to feed in stream.
REG_STREAM_ADDR_2 = 0xE6  # Addresses 5,6 to feed in stream.
REG_STREAM_ADDR_3 = 0xE8  # Addresses 7,8 to feed in stream.
REG_TORQUE = 0x10        # Motor PWM Duty. 4096 = 100%
REG_VOLTAGE = 0x12       # Motor Voltage. 100 = 1V
# Not a servo register: tags the Feather's INA260 current frames (signed mA).
REG_FEATHER_CURRENT = 0xF0

POS_PER_DEG = 4096 / 90
INA260_MA_PER_LSB = 1.25


def write_pos_turn(servo_id, can_id, angle, turn):
    data = struct.pack(
        "<BBBHBH",
        ord('W'), servo_id,
        REG_POSITION_NEW, angle, REG_TURN_NEW, turn
    )
    return Message(id=can_id, data=data, extended=EXTENDED)


def DEG_TO_POS(degrees):
    return (int(degrees % 360 * 4096 / 90), int(degrees / 360))


def print_reply(msg):
    data = msg.data
    if len(data) == 8 and data[0] == ord("V"):
        _, sid, a, va, b, vb = struct.unpack("<BBBHBh", data)
        print(f"  servo {sid}: reg 0x{a:02X} = {va}, reg 0x{b:02X} = {vb}")
    elif len(data) == 5 and data[0] == ord('v'):
        _, sid, addr, res = struct.unpack("<BBBH", data)
        print(f"    servo {sid}: reg: 0x{addr:02X} = {res}")
    else:
        print(f"  id 0x{msg.id:X}: {bytes(data).hex()}")


# Latest streamed register values, keyed by (servo_id, register address), so
# servos don't overwrite each other. Filled by handle_frame() without
# printing, so the receive path stays fast.
latest = {}


def handle_frame(msg):
    """Store register values from a 'V'/'v' frame. Returns False for other frames."""
    data = msg.data
    if len(data) == 8 and data[0] == ord("V"):
        _, sid, a, va, b, vb = struct.unpack("<BBBHBh", data)
        latest[(sid, a)] = va
        latest[(sid, b)] = vb
        return True
    if len(data) == 5 and data[0] == ord("v"):
        _, sid, a, va = struct.unpack("<BBBH", data)
        latest[(sid, a)] = va
        return True
    return False


# ---- Hardware setup --------------------------------------------------------
# The transceiver must be out of standby for frames to reach the bus.
standby = DigitalInOut(board.CAN_STANDBY)
standby.switch_to_output(value=False)

cs = DigitalInOut(board.CAN_CS)
cs.switch_to_output()
spi = board.SPI()

# loopback/silent must be False, or nothing is sent on the real bus.
can_bus = CAN(spi, cs, baudrate=BAUDRATE)

_data_port = usb_cdc.data  # writes over to /dev/ttyACM1
if _data_port is None:
    raise RuntimeError(
        "usb_cdc.data is disabled: check boot.py and hard-reset the board")
serial_port = _data_port
serial_port.timeout = 0     # never block on serial reads


# INA260s: ALERT goes low (open drain, active low) when the current exceeds
# STALL_CURRENT, and stays low (latched) until the Mask/Enable register is
# read, so a spike shorter than the keypad scan interval is never missed.
INA_MASK_OVERCURRENT = 1 << 15
INA_MASK_LATCH = 1 << 0
STALL_LIMIT_MA = STALL_CURRENT * 1000
INA_AVERAGING_CODES = {
    1: AveragingCount.COUNT_1, 4: AveragingCount.COUNT_4,
    16: AveragingCount.COUNT_16, 64: AveragingCount.COUNT_64,
    128: AveragingCount.COUNT_128, 256: AveragingCount.COUNT_256,
    512: AveragingCount.COUNT_512, 1024: AveragingCount.COUNT_1024,
}
if INA_AVERAGING not in INA_AVERAGING_CODES:
    raise RuntimeError(f"INA_AVERAGING must be one of {sorted(INA_AVERAGING_CODES)}")

i2c = board.I2C()
for s in SERVOS:
    ina = INA260(i2c, address=s["ina_addr"])
    ina.averaging_count = INA_AVERAGING_CODES[INA_AVERAGING]
    ina.alert_limit = int(STALL_LIMIT_MA / INA260_MA_PER_LSB)
    # one write: over-current alert, latched, active-low polarity
    ina.mask_enable = INA_MASK_OVERCURRENT | INA_MASK_LATCH
    s["ina"] = ina
    s["stalled"] = False

# key_number in keypad events == index into SERVOS
alert_keys = keypad.Keys(
    tuple(getattr(board, s["alert_pin"]) for s in SERVOS),
    value_when_pressed=False,   # ALERT is active low
    pull=True,                  # ALERT is open drain: needs a pull-up
    # The alert is latched, so no debouncing is needed: scan every 2 ms
    # (default 20 ms) and react on the first low reading.
    interval=0.002,
    debounce_threshold=1,
)


# ---- Serial -> CAN ----------------------------------------------------------
# Accepted instructions: first byte -> total frame length.
#   'W' two-register write: ['W', id, addrA, A_lo, A_hi, addrB, B_lo, B_hi]
#   'w' one-register write: ['w', id, addr, lo, hi]
FRAME_LENS = {0x57: 8, 0x77: 5}
MIN_FRAME_LEN = 5
RX_STALE_S = 0.5            # drop a partial frame if no more bytes arrive for this long


def next_frame_start(buf, start):
    """Index of the next 'W' or 'w' at or after start, or -1 if none."""
    for k in range(start, len(buf)):
        if buf[k] in FRAME_LENS:
            return k
    return -1


class Bridge:
    """Serial receive state shared across loop passes."""

    def __init__(self):
        self.rx_buf = bytearray()   # bytes not yet forwarded as a full frame
        self.rx_last = 0.0          # time the last serial bytes arrived


async def serial_to_can(bridge: Bridge):
    """Buffer incoming serial bytes and forward every complete 'W' (8-byte)
    or 'w' (5-byte) frame to CAN. Partial frames wait for more data."""
    while True:
        now = time.monotonic()
        n = serial_port.in_waiting
        if n:
            bridge.rx_buf.extend(serial_port.read(n))
            bridge.rx_last = now
        elif bridge.rx_buf and now - bridge.rx_last > RX_STALE_S:
            print(f"dropping stale partial frame: {bytes(bridge.rx_buf).hex()}")
            bridge.rx_buf = bytearray()

        while len(bridge.rx_buf) >= MIN_FRAME_LEN:
            frame_len = FRAME_LENS.get(bridge.rx_buf[0])
            sid = bridge.rx_buf[1]
            # Resync if the buffer doesn't start with a plausible frame
            # (a 'W'/'w' byte inside a data value has the wrong servo ID).
            if frame_len is None or (sid != 0 and sid not in SERVO_CAN_IDS):
                j = next_frame_start(bridge.rx_buf, 1)
                print(f"resync: dropped {j if j >= 0 else len(bridge.rx_buf)} byte(s)")
                bridge.rx_buf = bridge.rx_buf[j:] if j >= 0 else bytearray()
                continue
            if len(bridge.rx_buf) < frame_len:
                break   # e.g. a 'W' with only 5-7 bytes so far: wait for the rest
            frame = bytes(bridge.rx_buf[:frame_len])
            bridge.rx_buf = bridge.rx_buf[frame_len:]
            # Route to the addressed servo's CAN ID; broadcast (0) goes
            # to every distinct CAN ID in use.
            ids = set(SERVO_CAN_IDS.values()) if sid == 0 else (
                SERVO_CAN_IDS[sid],)
            for can_id in ids:
                can_bus.send(Message(id=can_id, data=frame, extended=EXTENDED))

        await asyncio.sleep(INPUT_COMMAND_FREQUENCY)


# ---- CAN -> serial ----------------------------------------------------------
async def can_to_serial(listener):
    """Forward the servos' 'V'/'v' replies to the host."""
    while True:
        for _ in range(MAX_FRAMES_PER_PASS):
            if not listener.in_waiting():
                break
            msg = listener.receive()
            if msg is None:
                break
            if handle_frame(msg):
                serial_port.write(msg.data)
        await asyncio.sleep(0)


# ---- Current sensing ----------------------------------------------------------
def send_current(servo, current_ma):
    """Report one servo's current to the host as a 'v' frame."""
    ma = max(-32768, min(32767, int(current_ma)))
    serial_port.write(struct.pack(
        "<BBBh", ord('v'), servo["sid"], REG_FEATHER_CURRENT, ma))


async def current_stream():
    """Send every servo's current to the host at STREAM_FREQUENCY."""
    period = 1 / STREAM_FREQUENCY
    while True:
        for s in SERVOS:
            send_current(s, s["ina"].current)
        await asyncio.sleep(period)


def set_emg_mode(servo, mode):
    """Write emergency mode `mode` to a servo's REG_POWER_CONFIG bits 10:9.
    0 = normal (releases an E-stop), 1 = free, 2 = hold, 3 = speed down."""
    data = struct.pack("<BBBH", ord('w'), servo["sid"],
                       REG_POWER_CONFIG, (mode & 0x3) << 9)
    can_bus.send(Message(id=servo["can_id"], data=data, extended=EXTENDED))


async def clear_when_recovered(servo):
    """Wait until the current has stayed below the limit for
    STALL_RELEASE_DELAY seconds, then release the E-stop (if
    STALL_AUTO_RELEASE) and clear the INA260's latched alert so the next
    stall is reported again."""
    period = 1 / STREAM_FREQUENCY
    below_since = None
    while True:
        now = time.monotonic()
        if servo["ina"].current >= STALL_LIMIT_MA:
            below_since = None
        elif below_since is None:
            below_since = now
        elif now - below_since >= STALL_RELEASE_DELAY:
            break
        await asyncio.sleep(period)

    sid = servo["sid"]
    if STALL_AUTO_RELEASE:
        set_emg_mode(servo, 0)
        print(f"servo 0x{sid:02X}: current below {STALL_CURRENT} A for "
              f"{STALL_RELEASE_DELAY} s, E-stop released")
    else:
        print(f"servo 0x{sid:02X}: current below {STALL_CURRENT} A, "
              "E-stop left on for the host to release")
    _ = servo["ina"].alert_function_flag    # reading Mask/Enable clears the latch
    servo["stalled"] = False
    # If the current went over again straight away, ALERT may never have been
    # seen going high, so no new press event would come. reset() re-reports
    # any pin still held low as a fresh press (stalled servos ignore it).
    alert_keys.reset()


async def stall_monitor():
    """React to INA260 ALERT (over-current) events: E-stop the servo and
    report the current to the host."""
    while True:
        event = alert_keys.events.get()
        if event is None:
            await asyncio.sleep(0.001)
            continue
        if not event.pressed:
            continue
        servo = SERVOS[event.key_number]
        if servo["stalled"]:
            continue
        servo["stalled"] = True
        set_emg_mode(servo, STALL_EMG_MODE)
        # The INA260 does not keep the reading that tripped the alert, and
        # this one is taken after the E-stop, so it can be below the limit.
        current_ma = servo["ina"].current
        send_current(servo, current_ma)
        print(f"STALL servo 0x{servo['sid']:02X}: alert, current went over "
              f"{STALL_CURRENT} A (now {current_ma:.0f} mA), "
              f"E-stop mode {STALL_EMG_MODE}")
        asyncio.create_task(clear_when_recovered(servo))


async def main():
    with can_bus.listen(timeout=0) as listener:
        await asyncio.gather(
            serial_to_can(Bridge()),
            can_to_serial(listener),
            current_stream(),
            stall_monitor(),
        )

asyncio.run(main())
