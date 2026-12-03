# PAROL6 on Raspberry Pi 4 + Raspberry Pi Pico

```
Raspberry Pi 4 (Python)                USB      Raspberry Pi Pico (C, RP2040)             24 V
 parol_pico.py / parol_cli.py   <------------>   core 0: USB protocol, TMC5160 SPI setup
 - trajectory planning (10 ms segments)          core 1: 50 kHz step generator (RAM)   --> 6x TMC5160 --> 6x NEMA17
 - homing sequence, joint limits                 - home sensors, E-stop sense, watchdog
 - driver currents, calibration
```

## 1. Drivers

**Use 6× TMC5160 "stepstick" modules, SPI version** (the same chip as the official PAROL6 board).

| Joint motor (PAROL6 BOM) | Rated | Run current set in config |
|---|---|---|
| 17HS24-2104S, 60 mm (×2, heavy joints) | 2.1 A | 1.5 A |
| 17HS16-2004S1, 40 mm (×3) | 2.0 A | 1.2–1.4 A |
| 17HS08-1004S, 20 mm (×1) | 1.0 A | 0.7 A |

Why TMC5160:
- **Current headroom:** up to ~3 A RMS with a heatsink. The 2.1 A motors on the shoulder joints need it.
- **Software control over SPI:** the Pi sets current and microstepping. It can also read diagnostics (open load = loose motor wire, overtemperature).
- **Smooth motion:** 256× interpolation, so steps are quiet and smooth.

Why not the alternatives:
- **TMC2209:** fine for the 1 A wrist motor, but too weak for the 2 A joints without heavy cooling.
- **A4988 / DRV8825:** noisy, overheat at these currents, no diagnostics.
- **DM542 / TB6600:** bulky, need 5 V logic, current only set with DIP switches.

When buying, check two things:
1. The module exposes **SDI, SDO, SCK, CSN** pins and runs in **STEP/DIR mode** (SD_MODE = 1). This is standard on the SPI modules.
2. The **sense resistor value** (usually 0.075 Ω, sometimes 0.05 or 0.11). Put it in `rsense_ohm` in the config, otherwise the currents will be wrong.

Each module also needs:
- a heatsink and a fan (the PAROL6 docs require active cooling),
- a 100 µF capacitor on VM if the module has none.

⚠ **Never plug or unplug a motor while 24 V is on.** It destroys TMC drivers.

## 2. Wiring

### Pico pin map (`firmware/pico/pins.h`)

| Function | GP pins |
|---|---|
| STEP J1..J6 | 2, 4, 6, 8, 10, 12 |
| DIR J1..J6 | 3, 5, 7, 9, 11, 13 |
| ENN (all drivers' EN, active low) | 14, plus **10 kΩ pull-up to 3V3** so drivers stay off while the Pico boots |
| Motor-power sense (E-stop) | 15 |
| SPI: MISO / CS / SCK / MOSI | 16 / 17 / 18 / 19 |
| Home sensors J1..J6 (active low) | 20, 21, 22, 26, 27, 28 |
| free | 0, 1 (UART debug or gripper valve) |

### SPI daisy chain

The Pico doesn't have enough pins for 6 separate chip-selects, so the drivers are chained and share one CS:

```
Pico MOSI ─> J1 SDI   J1 SDO ─> J2 SDI   ...   J6 SDO ─> Pico MISO
SCK and CS go to all six drivers.   VIO (logic) = Pico 3V3.   GND common.
```

The `drivers` command in the console reads every chip's version register. If one link in the chain is broken, it names the joint.

### Power and E-stop

E-stop must be hardware. Software only gets *told* about it.

```
24 V PSU ──[E-stop NC]──> relay/contactor coil
24 V PSU ──[contactor contact]──> VM of all drivers  (= motor power)

Motor rail ──4.7k──> PC817 LED ──> GND      PC817 transistor: E -> GND, C -> GP15
```

When motor power is present, GP15 reads LOW. When the E-stop is pressed, it reads HIGH, and the firmware:
- stops motion,
- disables the drivers,
- forgets the homing.

The Pi and Pico are powered separately (5 V), so they keep running during an E-stop.

Note: when motor power is cut, the arm sags (no holding torque). That's why re-homing is mandatory after an E-stop.

### Home sensors

- **Mechanical switch (ZW12-3):** COM → GND, NO → GP pin. Add 1 kΩ in series and 100 nF to GND near the Pico to filter noise.
- **24 V inductive NPN sensor:** always go **through a PC817 optocoupler**. Wire it as: 24 V → 2.2 kΩ → LED → sensor output; transistor E → GND, C → GP pin. Some NPN sensors have an internal pull-up to 24 V, which would destroy the Pico if connected directly.

Common ground: the PSU 0 V, the drivers' GND and the Pico GND must all be connected.

## 3. Build and flash

```bash
# Pico firmware (on the Pi or a PC)
git clone --depth 1 --branch 2.1.1 https://github.com/raspberrypi/pico-sdk.git
(cd pico-sdk && git submodule update --init lib/tinyusb)
export PICO_SDK_PATH=$PWD/pico-sdk
sudo apt install cmake ninja-build gcc-arm-none-eabi libnewlib-arm-none-eabi
cmake -S firmware/pico -B firmware/pico/build -G Ninja && ninja -C firmware/pico/build
```

Then hold BOOTSEL on the Pico, plug in USB, and copy `firmware/pico/build/parol_pico.uf2` to the drive that appears. A prebuilt `parol_pico.uf2` is included.

```bash
# Raspberry Pi
pip install pyserial
sudo usermod -aG dialout $USER     # serial port access, re-login after
python3 raspberry/parol_cli.py
```

## 4. First power-up (do it in this order)

1. **Pico on USB, no 24 V.** Run `status`. Press each home sensor by hand and check that `[sensor active]` shows on the right joint.
2. **24 V on, motors connected (power off while connecting!).** Run `drivers`, which checks all 6 chips and sets currents.
3. **Hand on the E-stop.** Run `enable`, then `home 5` (one joint only).
   - If the joint moves **away** from its sensor, change `invert` or `home_at` for that joint in `parol_config.json`.
4. Repeat step 3 for each joint. Then run `home` (all joints, order from `home_order`).
5. **Calibrate.** Run `standby`. Jog with `jog <j> <deg>` until the arm is exactly in the PAROL6 standby pose (from the docs). Then run `calibrate` and `save`.
6. **Move.** Use `move a1 … a6 [speed]` or the Python API.

In `RobotConfig.parol6()`, the values that **must be checked on your build** are:
- `home_at` / `invert` (which end of each joint the sensor is at, and motor direction),
- which motor sits on which joint (affects `run_ma`),
- `home_order` (order that avoids collisions).

Ratios and joint limits come from the PAROL6 docs.

## 5. Python API

```python
from parol_pico import Robot
with Robot.connect() as r:
    r.setup_drivers(); r.enable(); r.home()
    r.move_joints([0, -90, 180, 0, 0, 180])            # degrees, all joints arrive together
    r.move_joints([30, -60, 200, -45, 40, 90], speed=0.5, wait=False)
    ...                                                 # vision etc. while it moves
    r.wait_idle()
    print(r.joints(), r.driver_status(1))
```

Faults raise `RobotFault`: E-stop, limit hit, overspeed, homing failure.

To recover, call `reset()`, which refuses while the E-stop is still pressed. After an E-stop you must also call `home()` again.

## 6. Protocol (one text line each way; `screen /dev/ttyACM0` works for debugging)

| Command | Reply |
|---|---|
| `PING` | `OK PING parol-pico 1.0` |
| `STAT` | `OK STAT <IDLE/RUN/HOMING/FAULT/ESTOP> homed=0x3f lim=0x00 pwr=1 qfree=128 pos=p1,…,p6` |
| `SEG <id> <dt_us> p1 … p6` | `OK SEG <id> <qfree>`: be at these absolute step positions in dt (multiple of 20 µs) |
| `HOME <j> <±1> <steps/s> <backoff> <max_travel>` | `OK HOME j`, later `EV HOMED j` / `EV HOMEFAIL j` |
| `EN 0/1`, `STOP`, `RESET`, `SETPOS j v` | `OK …` |
| `TMCW j reg val` / `TMCR j reg` | raw TMC5160 register access |
| async events | `EV IDLE id`, `EV LIMIT j`, `EV OVERSPEED j`, `EV ESTOP`, `EV POWER`, `EV REBOOT` |

## 7. Tests

```bash
make -C firmware test          # 1197 checks of the motion core
make -C firmware sim && python3 raspberry/test_e2e.py   # Pi library <-> simulated Pico, 18 checks
```

The simulator (`firmware/sim`) runs the **same C motion core** in real time on a virtual serial port. You can develop the Pi software and vision without the arm:

```
./firmware/build/parol_sim
python3 raspberry/parol_cli.py --port /dev/pts/N
```

## 8. Known limits / next steps

- **Open loop.** Lost steps are not detected; re-home if the arm hits something. TMC5160 StallGuard (`drvstat`) could detect stalls later.
- **`STOP` is immediate (no deceleration).** At high speed it can lose steps, so re-home after an emergency stop at speed.
- **Joint-space moves only for now.** Next step is Cartesian moves (IK, e.g. Peter Corke's robotics-toolbox with the PAROL6 DH table), which vision also needs.
- **Firmware updates via the signed update system.** The Pi can flash the Pico with `picotool load -x parol_pico.uf2 -f`, so the `.uf2` can go in the same signed bundle.
