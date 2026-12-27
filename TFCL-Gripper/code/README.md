# TFCL-Gripper electronics and software

The sensor boards stream measurements to the host. The OpenRB controls motor position and PWM. The firmware does **not** stop the jaws on a load-cell threshold. Keep motor power disconnected for sensor setup.

**Sampling and latency.** In our tests, the HX711 boards supplied with the [load cell kit](../BUILD.md#load-cell-readout) produced 10 readings per second and showed substantial latency. The 115200 baud setting below is the serial link speed. For faster feedback, see the [ADS1220 option and required changes](../BUILD.md#load-cell-readout).

## Connections

| Module | Connection | Stream |
|---|---|---|
| Left beam | One HX711 to a UNO, SCK → A0, DOUT → A1 | 115200 baud, left,millis,counts |
| Right beam | Separate HX711 to a Nano, same pins | 115200 baud, right,millis,counts |
| Left and right FlexiTac | One Nano per pad, [sensor fabrication and wiring](https://flexitac.github.io/) | 2 Mbaud, AA 55 then L or R and 512 bytes |
| OpenRB-150 | USB CDC to host, Serial1 to two XL430-W250-T motors | ID 1 left, ID 2 right, protocol 2.0 at 1 Mbaud |
| Status | OpenRB Serial3 TX → compatible CP2102 RX, common ground | 1 Mbaud, 50 Hz |

Match each beam’s excitation leads to E+ / E− and differential signal to A+ / A− using its datasheet. Wire supply, logic level and common ground according to the [HX711 breakout documentation](https://learn.sparkfun.com/tutorials/load-cell-amplifier-hx711-breakout-hookup-guide/all) and your board. Wire colours vary. Do not connect the motor supply to the sensor electronics.

## Setup

Run from this directory with Python 3.11. The explicit-port reader works on Windows and Linux. Auto-discovery, flashing and motor tools target Linux. Use a virtual environment.

```sh
python -m pip install -r requirements.txt
python -m unittest discover -s tools
```

Install Arduino CLI and the board packages. These commands compile dependencies locally and do not flash hardware.

```sh
arduino-cli core update-index --additional-urls https://raw.githubusercontent.com/ROBOTIS-GIT/OpenRB-150/master/package_openrb_index.json
arduino-cli core install arduino:avr
arduino-cli core install OpenRB-150:samd@0.2.1 --additional-urls https://raw.githubusercontent.com/ROBOTIS-GIT/OpenRB-150/master/package_openrb_index.json
arduino-cli lib install Dynamixel2Arduino@0.8.2
arduino-cli board list
```

In [devices.yaml](config/devices.yaml) replace each placeholder with the verified serial path. Check the Nano bootloader choice. Attach one board at a time when assigning sides. The next commands **overwrite firmware**. Use only the line for the connected board. The FlexiTac helper fetches the pinned upstream sketch and adds a side byte, as described [here](firmware/flexitac/README.md).

```sh
bash tools/flash.sh loadcell_left
bash tools/flash.sh loadcell_right
bash tools/flash.sh flexitac_left
bash tools/flash.sh flexitac_right
```

## Calibrate each beam independently

1. Leave the assembled jaw unloaded in its operating orientation. Run the reader with the actual port. On Windows use a name such as COM5 in place of the Linux device path.

   ```sh
   python tools/read_loadcell.py left /dev/ttyUSB0
   ```

2. Wait for the median of 20 tare samples. Apply a known normal force at the pad centre with a reference gauge or a supported mass aligned with the sensing axis. For a mass in kg, use F = m × 9.80665 N/kg. Record the steady difference from tare.
3. Divide signed counts by applied newtons. For example, −2000 counts under 2 N gives −1000 counts/N. Substitute your measured slope. Start unloaded each time.

   ```sh
   python tools/read_loadcell.py left /dev/ttyUSB0 --counts-per-n -1000
   ```

4. Verify zero return and a second independent load. Repeat on the right using its own port, side and slope. Recheck tare when orientation or cable routing changes. Keep the two normal-force readings separate. Adding both readings double-counts a balanced pinch.

For the combined view, connect all four side-tagged CH340 sensor boards. The monitor and viewer display counts relative to baseline. They do not apply the single-port slope. Press one pad at a time and check that the matching heatmap and load trace respond.

```sh
python tools/monitor_sensors.py --seconds 30
python tools/visualize_sensors.py
```

## Motor commissioning

Check the [original setup](../../code.md) for motor IDs. The supplied scan and diagnostic sketches help check IDs and baud. The optional baud sketch changes device settings. Flash the controller with `bash tools/flash.sh gripper` only after verifying the port, motor IDs and travel. The driver expects a single OpenRB and a single CP2102.

**Motion warning** — Initialization sweeps the jaws to find limits. Keep hands and objects out, verify the mechanical stops, provide an independent power cutoff and monitor the first sweep. The controller can maintain a command after the host exits. Only run `python tools/gripper.py init` when ready for full motion. Position commands are normalized from 0 (open) to 1 (closed). PWM is open loop. The host examples provide no force interlock.

Offline checks cover the two HX711 builds, two patched FlexiTac builds, OpenRB controller, scan, baud and diagnostic sketches, plus Python protocol tests. No board was flashed as part of these checks.
