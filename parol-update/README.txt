# PAROL6 + Raspberry Pi 4 — control, vision, secure updates

## 1. Hooking the motors to the Pi

**Don't generate STEP pulses for 6 motors directly from Pi GPIO.** Linux isn't real-time:
pulse jitter → lost steps, noise, rough motion. Split the job:

```
Raspberry Pi 4 (Linux, Python)            real-time MCU                 drivers / motors
 - GUI, vision, ML, IK, path planning  →   - STEP/DIR pulse generation →  6× driver → 6× NEMA17
 - update client                USB/UART   - limit switches, homing
                                           - E-stop input
```

| Option | When | Notes |
|---|---|---|
| **A. Official PAROL6 control board** (STM32F446 + TMC5160) | you have / can buy it | Pi ↔ board over USB. Use the official PAROL6 Python API. Least work. |
| **B. Raspberry Pi Pico (RP2040) as motion MCU** | you have loose drivers | PIO state machines give jitter-free STEP pulses for 6 axes (8 SMs). Pi sends trajectory points over USB-CDC. Best learning project. |
| C. Klipper (Pi host + any MCU) | want something ready | Designed for 3D printers; works for steppers but not built for 6-DOF arms. |
| D. pigpio DMA waveforms on GPIO | testing 1 motor only | OK for bring-up, not for coordinated 6-axis motion. |

Wiring rules (any option):
- Pi/Pico logic is **3.3 V**. TMC-type driver sticks accept 3.3 V logic; opto-isolated
  drivers (DM542/TB6600 style) want ~5 V / 10 mA → put a 74HCT245 buffer between.
- Common GND between MCU and driver logic; motors on a separate 24 V supply.
- **E-stop must cut motor power in hardware** (relay/contactor or driver ENABLE line pulled
  by the switch itself), not just send a message to software.
- PAROL6 uses 32 microsteps, ratios J1 6.4:1, J2 20:1, J3 18.095:1, J4 4:1, J5 4:1, J6 10:1
  → steps/deg = 6400 × ratio / 360.

## 2. Camera + ML roadmap

1. **Camera**: Pi Camera Module 3 (or USB cam) + OpenCV. Calibrate intrinsics with a chessboard.
2. **Hand–eye calibration**: ArUco marker on the gripper → `cv2.calibrateHandEye` →
   transform camera → robot base. Without this, vision can't tell the arm where to go.
3. **First vision task (no ML)**: colour/ArUco detection → pick object on a flat table
   (pixel + known table height → XYZ) → inverse kinematics → pick & place.
4. **ML**: YOLO (Ultralytics) exported to NCNN/TFLite runs a few FPS on Pi 4; for real-time use a
   Hailo-8L or Coral accelerator. Train on your own photos of tools (garage) / parts (conveyor).
5. Ship ML models **as signed update bundles** — same pipeline as code, so a model can't be swapped either.

## 3. Secure update system (this repo)

Files:
- `common.py` — canonical JSON, Ed25519 signing, threshold verification, expiry check
- `release_tool.py` — server/developer side: keys, `root.json`, signed per-class releases
- `robot_updater.py` — client on the Pi: verify → download → stage → switch → health check → rollback
- `demo.py` — 12 scenarios incl. attacks; `python3 demo.py` (needs `pip install cryptography`, Python ≥ 3.12)

### Server layout (any static HTTPS host / mirrors — mirrors are NOT trusted)
```
root.json                         signed by offline ROOT key: public keys + policy per class
home/manifest.json                signed: class, version (counter), expires, bundle sha256+size
home/packages/home-1.3.0.tar.gz
production/manifest.json          needs 2 signatures (developer + QA)
production/packages/...
```

### Threat model → mechanism (Д / Ц / К)

| Property | Threat | Mechanism |
|---|---|---|
| **Целостность** | modified bundle on server / in transit | sha256 + size in signed manifest |
| Целостность | fake update from attacker | Ed25519 signatures; unknown keys ignored |
| Целостность | one stolen developer key → factory robots | production class needs **2-of-2** (dev + QA) |
| Целостность | home build pushed to factory robot | class name inside signed data + per-class key policy |
| Целостность | old vulnerable version replayed (**rollback**) | monotonic manifest version on device |
| Целостность | server keeps serving stale metadata (**freeze**) | `expires` field, short for home (7 d) |
| Целостность | malicious tar (`../../etc/…`) | `tarfile` `filter="data"` |
| Целостность | stolen signing key | offline root key can rotate keys (`root.json` v2 signed by old + new root) |
| **Доступность** | server down / DDoS | multiple mirrors, fallback, timeouts |
| Доступность | endless-data / huge file | size caps from signed manifest |
| Доступность | bad release bricks robot | A/B slots, atomic symlink switch, health check, auto rollback, bad version blacklisted |
| Доступность | update stops conveyor mid-shift | production: download+verify, **stage**, install only on operator `apply` |
| Доступность | power loss during update | atomic `os.replace` for state, symlink and slots |
| **Конфиденциальность** | bundles are public → not required | HTTPS only hides *what* is downloaded. If you later sell per-customer modules: encrypt bundle with a per-device key (X25519 + AES-GCM) — signature stays the same |

### Known limits (good to mention in the course work)
- Anti-rollback counter lives in `state.json`: someone with root on the Pi can reset it. Real
  devices keep it in TPM / secure element / MCU OTP fuses.
- Private keys are unencrypted PEM in the demo. Real: root offline, release keys on a hardware
  token (YubiKey / smart card) or HSM.
- Root of trust is the Pi's SD card. Full chain needs secure boot (Pi 4 has none by default;
  Pi 5 / CM4 have signed boot), and STM32 firmware updates need signed images in the bootloader.
- Industry reference designs: **TUF** (The Update Framework) and **Uptane** (cars). This is a
  simplified TUF — worth citing.

### Using it on the robot
```
# developer
python3 release_tool.py init-keys --keys keys/
python3 release_tool.py make-root --keys keys/ --repo site/
python3 release_tool.py release --keys keys/ --repo site/ --class home --src build/ --release 1.0.0
python3 release_tool.py release --keys keys/ --repo site/ --class production --src build/ \
        --release 1.0.0 --signers release,qa --days 30
# robot (systemd timer, e.g. every hour)
python3 robot_updater.py --device /opt/parol check
python3 robot_updater.py --device /opt/parol apply      # production, operator approved
```
Bundle must contain `selftest.py` (exit 0 = healthy). Your robot service runs from `/opt/parol/current/`.
