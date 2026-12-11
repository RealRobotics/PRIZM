# Can Feather Firmware

This folder contains backups of the firmware for the [Adafruit Feather RP2040 CAN BUS](https://learn.adafruit.com/adafruit-rp2040-can-bus-feather/overview).

To use this, connect the Feather through USB to your computer, copy the ```boot.py```, ```code.py``` and ```settings.toml``` files in the ```CIRCUITPY``` directory, install the libraries (`.venv/bin/circup install adafruit_mcp2515 adafruit_ina260 asyncio`) and reset.

## Developing without the board

A local venv gives the editor (Pylance/pyright) CircuitPython stubs and the `adafruit_mcp2515`, `adafruit_ina260` and `asyncio` libraries, so imports, autocomplete and type checks work with the Feather unplugged. The code still only *runs* on the board.

```bash
python3 -m virtualenv .venv        # or `python3 -m venv .venv` if python3-venv is installed
.venv/bin/pip install -r requirements-dev.txt
.venv/bin/circuitpython_setboard adafruit_feather_rp2040_can   # board-specific `board` pins
.venv/bin/pyright                  # type-check boot.py and code.py
```

`pyrightconfig.json` points the editor at `.venv`. Open this folder in VS Code, or select `.venv/bin/python` as the interpreter. When the board is plugged in, `.venv/bin/circup install adafruit_mcp2515 adafruit_ina260 asyncio` installs the libraries onto `CIRCUITPY`.

## Current sensing and stall protection

Each servo has an Adafruit INA260 on I2C (STEMMA QT). In `settings.toml`, each servo `n` sets `INA_ADDR_n`, the sensor's I2C address, and `INA_ALERT_PIN_n`, the board pin wired to that sensor's ALERT pin (for example `"D5"`).

- **Reporting:** at `STREAM_FREQUENCY` the Feather sends each servo's current on the data port as `['v', servo_id, 0xF0, mA_lo, mA_hi]`. The value is signed mA. 0xF0 is not a real servo register: it only marks these frames.
- **Stall:** the INA260 pulls ALERT low (latched) when the current goes over `STALL_CURRENT` amps. The Feather then:
  - E-stops that servo by writing `STALL_EMG_MODE << 9` to `REG_POWER_CONFIG` (0x46). Mode 1 is free, 2 is hold, 3 is speed down.
  - Prints the event on the console.
  - Sends the current frame straight away.
- **Releasing and re-arming:** once the current has stayed below the limit for `STALL_RELEASE_DELAY` seconds, the Feather writes 0 to `REG_POWER_CONFIG` to release the E-stop. It then clears the latch, so the next stall triggers again. Set `STALL_AUTO_RELEASE = 0` to leave the E-stop on instead. The host then releases it by sending `['w', servo_id, 0x46, 0x00, 0x00]`.

## Serial ports

`boot.py` enables both USB serial interfaces, so the Feather shows up as two ports:

| Interface | Linux device (typical) | Stable name | Used for |
| --- | --- | --- | --- |
| if00 (console) | `/dev/ttyACM0` | `/dev/serial/by-id/usb-Adafruit_Feather_RP2040_CAN_<serial>-if00` | REPL and `print()` output |
| if02 (data) | `/dev/ttyACM1` | `/dev/serial/by-id/usb-Adafruit_Feather_RP2040_CAN_<serial>-if02` | Data link that `code.py` reads and writes |

The `ttyACM` numbers can change (for example to `ttyACM2` after a replug while the old port is still held open), so prefer the `by-id` names. The `<serial>` part is different on every board. On the Navigator, the udev rule below also creates `/dev/feather-data` for the data port of whichever Feather RP2040 CAN is plugged in.

When testing by hand with `cat`/`echo`, put the port in raw mode first, or the Linux tty echoes the Feather's output back into it:

```bash
stty -F /dev/ttyACM1 115200 raw -echo
```

Anything that sends a Ctrl-C (`0x03`) to the **console** port stops `code.py` and drops the board to the REPL. Send Ctrl-D to the console port, or press reset, to start it again.

## UDP bridge through the BlueROV2 Navigator (BlueOS)

The Feather can be plugged into a USB port of the Navigator's Raspberry Pi and reached from the topside laptop over UDP:

```text
laptop 192.168.2.1  --UDP-->  Pi 192.168.2.2:9000  --USB serial-->  Feather data port (if02)
laptop 192.168.2.1:9001  <--UDP--  Pi                <--USB serial--  Feather
```

From the laptop:

```bash
nc -4u 192.168.2.2 9000
```

Replies go to whoever sent the last packets and also to `192.168.2.1:9001`. With the test sketch, `PING` returns `PONG` and `ECHO <text>` returns `<text>`.

This was set up and tested on BlueOS 1.4.7 (Raspbian 11 host). The files are in [navigator/](navigator).

### From ROS (`hitech_bindings`)

`hitech_bindings` reaches the Feather through `udp_driver` (sender → `192.168.2.2:9000`, receiver on port 9001; see [`udp_config.yaml`](../hitech_bindings/config/udp_config.yaml)):

```bash
ros2 launch hitech_bindings joy_control.launch.py
```

```bash
ros2 launch hitech_bindings udp_driver.launch.py
```

`joy_control.launch.py` uses UDP by default. Add `transport:=serial` for a Feather plugged straight into the machine over USB. `serial_driver.launch.py` still does the same. `hitech_driver` listens on both `serial_read` and `udp_read`, publishes commands on both `/serial_write` and `udp_write`, and re-frames the incoming byte stream, so frames split across or packed into one message are handled.

Raw transport check (with the PING/ECHO test sketch):

```bash
ros2 topic pub --once /udp_write udp_msgs/msg/UdpPacket "{data: [80,73,78,71,10]}"
```

`ros2 topic echo /udp_read` should then show the bytes for `PONG\n`.

### What is installed on the Pi

- **`/usr/local/bin/bridges`**: BlueOS's own serial-to-UDP bridge program, copied out of the `blueos-core` container.
- **[`feather-bridge.service`](navigator/feather-bridge.service)** (`/etc/systemd/system/`): runs `bridges` on `/dev/feather-data` (115200 baud), so swapping in another Feather needs no changes. It restarts every 2 s whenever it exits, so it recovers after the Feather is unplugged and plugged back in. It also starts at boot. Before each start it puts the port in raw mode.
- **[`99-feather-no-probe.rules`](navigator/99-feather-no-probe.rules)** (`/etc/udev/rules.d/`): makes the Feather's ports root-only. Without it, BlueOS's Ping service, which probes every new serial port for Ping sonars, writes bytes to the console port. That stops `code.py` and leaves junk on the data port. The bridge service runs as root, so it is unaffected. On the Pi you need `sudo` to open the Feather's ports. The rule also adds the `/dev/feather-data` link to the data port (if02) of any Feather RP2040 CAN (USB ID `239a:8130`). Only plug in one such Feather at a time, or both will compete for the link.

### Why not the BlueOS "Bridges" page

BlueOS has a built-in serial bridge page, but on 1.4.7:

- it doesn't restart a bridge whose serial device disappears, so a replug kills the link until the bridge is re-added;
- saving the bridge settings fails (`'BridgeSettingsSpecV2' object has no attribute 'model_dump'`), so bridges don't survive a reboot and deleting them can leave orphaned processes.

Don't add a bridge for the Feather there as well, or it will compete with the service for the port. The Bridges page is expected to be empty.

### Install

Copy the files from this folder to the Pi (e.g. `scp navigator/* pi@192.168.2.2:/tmp/`), then on the Pi:

```bash
docker cp blueos-core:/usr/bin/bridges /tmp/bridges
```

```bash
sudo install -m 755 /tmp/bridges /usr/local/bin/bridges
```

```bash
sudo cp /tmp/feather-bridge.service /etc/systemd/system/ && sudo cp /tmp/99-feather-no-probe.rules /etc/udev/rules.d/
```

```bash
sudo udevadm control --reload && sudo systemctl daemon-reload && sudo systemctl enable --now feather-bridge
```

Then unplug and replug the Feather. Any Feather RP2040 CAN works without changes. For a different topside IP, change `192.168.2.1` in the same file.

### Check and troubleshoot

```bash
systemctl status feather-bridge
```

```bash
journalctl -u feather-bridge -f
```

- **"Failed to start" lines while the Feather is unplugged** are normal: the service keeps retrying until it comes back.
- **No reply at all:** check that `code.py` is running by reading the console. It should show `code.py`, not `REPL`:

  ```bash
  sudo sh -c 'stty -F /dev/ttyACM0 115200 raw -echo; timeout 6 cat /dev/ttyACM0'
  ```

- **Replies only sometimes arrive, and the journal shows `Timeout error while writing to serial port`:** check that nothing else has the data port open:

  ```bash
  sudo sh -c 'for p in /proc/[0-9]*; do ls -l $p/fd 2>/dev/null | grep -q ttyACM && tr "\0" " " < $p/cmdline && echo; done'
  ```

  If ArduPilot (`ardupilot_navigator ... -D /dev/serial/by-path/...usb-0:1.3:1.2`) shows up, the Feather has been added as an autopilot serial port in BlueOS (Autopilot Firmware → Serial ports, saved in `/root/.config/blueos/ardupilot-manager/settings.json`). Remove that entry and restart the autopilot. ArduPilot and the bridge both read the port, and ArduPilot takes most of the Feather's replies.
- **The heartbeat stalls (works only right after you open and close the console):** a terminal program like `screen` can leave the console port with `-hupcl`, so DTR stays up after it exits. CircuitPython then thinks a terminal is attached, and `print()` blocks `code.py` once nobody reads the console. Check with `sudo stty -a -F /dev/ttyACM0 | grep hupcl`, then drop DTR:

  ```bash
  sudo sh -c 'stty -F /dev/ttyACM0 hupcl; timeout 1 cat /dev/ttyACM0 >/dev/null'
  ```

- **First message after a replug is lost:** while the port is being opened, a little of the Feather's output can be echoed back into it and gets joined onto the first command. Send it again. The CAN firmware's frame parser resyncs on the next `W`/`w` byte anyway.

### Remove

```bash
sudo systemctl disable --now feather-bridge
```

```bash
sudo rm /etc/systemd/system/feather-bridge.service /etc/udev/rules.d/99-feather-no-probe.rules /usr/local/bin/bridges
```

```bash
sudo udevadm control --reload && sudo systemctl daemon-reload
```
