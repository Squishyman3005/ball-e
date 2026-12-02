# ball-e: remote-controlled ballbot

A three-wheeled robot that balances on top of a ball. An **ESP32-S3** on the robot reads an IMU and drives three
omni-wheel motors to keep the ball under its center of mass. An **ESP32-C3** handheld controller (joystick + OLED)
steers it over ESP-NOW.

```
 Controller (ESP32-C3)                         Robot (ESP32-S3)
 joystick + OLED  ── ESP-NOW, 50 Hz ──►  IMU (1 kHz) → tilt → PD balance ─┐
                                          joystick → user command ────────┼─► 3-wheel mix → 3 × DRV8871 → motors
                                          supervisor: IMU ok, not fallen   │   (clasp build: 3 leg servos)
                                          arming: button → (legs) → balance┘
```

## Hardware

**Robot**
- ESP32-S3 dev board (DevKitC-1 style, CH343 USB-serial, N8R8/N16R8; avoid the 1.8 V "R8V" variants)
- ICM-42688-P IMU breakout (I2C)
- 3 × GA25-370 gearmotor (12 V, 280 RPM, 1:21.3) with hall quadrature encoders (11 PPR)
- 3 × DRV8871 H-bridge
- Omni wheels: Motor 1 (front) 82 mm, Motors 2 and 3 48 mm. Wheels sit 120° apart seen from above.
- Clasp build only: 3 × Power HD 1501MG position servos, one per leg
- 3S LiPo for the motors. 5 V buck for the servos. The S3 currently runs on USB.

**Controller:** ESP32-C3 (Ai-Thinker ESP-C3-12F, CH340 USB-serial), SSD1306 128×64 I2C OLED, 5-pin analog
joystick module.

## Robot wiring

The pins below are the source of truth in `include/motor_config.h`, `include/imu_pins.h` and
`include/robot_config.h`.

### Motors and encoders

| Motor | Position | Wheel | DRV8871 IN1 | IN2 | Encoder A | Encoder B |
|---|---|---|---|---|---|---|
| M1 | front (0°) | 82 mm | GPIO11 | GPIO12 | GPIO6 | GPIO7 |
| M2 | 120° (back-right) | 48 mm | GPIO4 | GPIO5 | GPIO15 | GPIO17 |
| M3 | 240° (back-left) | 48 mm | GPIO47 | GPIO40 | GPIO41 | GPIO42 |

Per motor:
- DRV8871 **GND header → S3 GND**. If it comes loose, the motor stops; a screw terminal or a doubled wire helps.
- DRV8871 **VM header → nothing**. It carries battery voltage.
- DRV8871 power +/− → battery, with a 100–470 µF / 25 V+ capacitor across them.
- Motor wires → DRV8871 motor outputs.
- Encoder harness order: motor −, encoder GND, A, B, encoder 3V3, motor +.
- Encoder **3V3 → S3 3V3, never 5 V**. All three encoders can share one 3V3 pin. Encoder GND → S3 GND.

M3's IN1 is on GPIO47 because GPIO39 on the first board never reached the driver. Avoid these S3 pins: 0, 3, 45,
46 (strapping), 19/20 (USB), 26–37 (flash/PSRAM), 43/44 (UART0). GPIO10 is reserved for a future battery-voltage
divider.

### IMU (ICM-42688-P, I2C)

| IMU pin | S3 |
|---|---|
| SDA | GPIO1 |
| SCL | GPIO2 |
| SDO | GPIO13 (address select: 0x69) |
| INT / INT1 | GPIO14 (data-ready, 1 kHz) |
| CS | **not connected. Never ground it**: on this breakout it's tied to VCC, so grounding it shorts the supply. |

### Leg servos (clasp build)

| Leg | Signal | Power |
|---|---|---|
| 1 (M1's arm) | GPIO16 | 5 V buck |
| 2 (M2's arm) | GPIO18 | 5 V buck |
| 3 (M3's arm) | GPIO21 | 5 V buck |

Power the servos from the buck, not the S3. Each can draw about 2.5 A when stalled against the ball, so the buck
needs to supply around 3 A or more. **Buck GND → S3 GND.** The firmware moves only one servo at a time to keep the
peak current down.

### Power

```
Battery + → fuse (5 A) → switch → each DRV8871 power +
Battery − ─────────────────────── each DRV8871 power −      (heavy wire, 16–18 AWG)
DRV8871 GND header (thin jumper) → S3 GND                     (S3 powered by USB)
```

- **Order:** power on the S3 (USB) first, then the battery. Power off the battery first.
- **Emergency stop:** unplug the battery, or send `0` over serial. Unplugging the S3's USB also stops the motors
  (they coast).
- **Use a fuse and a keyed connector (e.g. XT60).** Never screw live battery leads into terminals. A momentary
  short while doing exactly that pushed battery current through the S3's ground and destroyed the first board.
- Before connecting the battery, check with a meter that battery + to − is open, and that no S3 pin connects to
  battery +.

## Firmware

Each folder in `src/` is one PlatformIO environment:

| Environment | Board | Purpose |
|---|---|---|
| `controller` | C3 | Joystick + OLED, sends `JoystickPacket` over ESP-NOW. **Final firmware.** |
| `robot` | S3 | Balancing firmware, legs fixed. **Final firmware.** |
| `robot_clasp` | S3 | Same, plus the leg servos lowering the wheels onto the ball. **Final firmware.** |
| `receiver` | S3 | Prints received joystick packets (ESP-NOW link test) |
| `motor_test` | S3 | One motor at a time: drive, self-test, encoder check (`n` selects the motor) |
| `motor2_test`, `motor3_test` | S3 | `motor_test` locked to Motor 2 / Motor 3 |
| `motors_all` | S3 | All three motors from one command, with an all-motor self-test |
| `imu_monitor` | S3 | Live IMU readout: accel, gyro, tilt, temperature |
| `leg_servo_test` | S3 | Finds each leg servo's up/down pulse widths, one servo at a time |

```bash
pio run                              # build every board firmware
pio run -e robot -t upload           # flash one
pio device monitor -e robot          # serial at 115200
pio test -e native                   # PC unit tests (balance math, drive mixing, arming, motor math)
pio test -e receiver -f test_imu     # IMU tests on the S3
```

If `pio` isn't on your PATH, use `~/.platformio/penv/bin/pio`.

### Bring-up order (new board or after rewiring)

1. **Meter checks**, everything unpowered: continuity on every jumper; VM headers open; battery + to − open.
2. **Motors**, robot lifted, battery off for the encoder checks:
   1. Run `motor_test` (or `motor2_test` / `motor3_test`). Turn each wheel by hand: the count should move about
      937 per wheel turn.
   2. Battery on, then press `t` for the self-test. If a motor's count goes down while driving forward, flip its
      `encReverse` in `motor_config.h`.
3. **All motors:** run `motors_all`. All three at a + command must turn the robot the same way round. Set
   `motorReverse` per motor until they do.
4. **IMU:** run `imu_monitor`. Leaning forward must give fwd > 0, and leaning right must give right > 0. If not,
   change `imuMount()` in `robot_config.h`.
5. **Wireless:**
   1. Flash `robot` (or `receiver`) and note the MAC it prints.
   2. Put that MAC in `RECEIVER_MAC` (`include/joystick_packet.h`).
   3. Reflash `controller`.
6. **Directions:** with `robot` flashed, hold the robot upright on the ball. Keys `f`/`b`/`l`/`r` must roll the
   ball forward/back/left/right. If the ball goes the opposite way, flip `WHEEL_DRIVE_FLIP`.
7. **Balance:** with a hand spotting the robot, press the stick button. Raise `kp`, then add `kd`
   (`robot_config.h`).
8. **Clasp build:**
   1. Run `leg_servo_test` and record `LEG_UP_US` / `LEG_DOWN_US` for each leg.
   2. Flash `robot_clasp`.

## Using the robot

Keep the robot **still for about 1 s after power-on** while the gyro calibrates. The motors stay off until you
start it.

| Action | `robot` | `robot_clasp` |
|---|---|---|
| Short press of the stick button (robot within 5° of upright) | start balancing | lower legs one at a time (1 → 2 → 3), settle 0.3 s, then balance |
| Press while running | motors off, on the press itself | motors off, **legs stay down** (still clamped) |
| Short press with legs already down | n/a | balance again |
| Hold the button 1 s while stopped | n/a | raise legs one at a time (3 → 2 → 1) |
| Tilt past 30° | motors off until stood back within 5°, then press again | same; legs hold |
| Joystick link lost (>200 ms) | keeps balancing, stick input ignored | same |

Serial keys (115200 baud):

| Key | Action |
|---|---|
| `0` | stop (motors off) |
| `1` | same as a short button press |
| `f` `b` `l` `r` | direction test while stopped: push forward/back/left/right at 25% for 0.5 s |
| `y` | direction test: spin in place (tangential-wheel builds only; radial wheels can't spin the robot) |
| `d` `u` | clasp build only: lower / raise the legs without balancing |
| `m` | toggle the Fixed / Priority output budget |
| `h` | help |

The log runs at 20 Hz:

```
balancing  fwd=  +2.1 right=  -0.4 cmd=+0.08,-0.02,-0.06 mm/s= +40, -12, -30 joy=+0.00,+0.35 legs=1.00,1.00,1.00
```

### How the control works

- **Tilt:** a complementary filter combines the gyro (smooth, but drifts) with the accelerometer (drift-free, but
  noisy). See `lib/balance/src/tilt.*`.
- **Balance:** a PD controller on tilt. The push vector points the way the robot leans, which drives the ball back
  under it. See `balanceCommand()` in `control.*`.
- **Joystick:** with the *Priority* budget, balancing takes whatever output it needs and the stick gets the
  leftover headroom, up to `userMax`. The stick can never starve the balance loop. See `mix()`.
- **Wheels:** each omni wheel pushes radially, straight in toward or out from the centre along its own position,
  and each wheel's share is a projection of the push vector. Radial wheels can't spin the robot, so there is no
  yaw control (the yaw-damping term only applies to a tangential build). The 82 mm wheel's command is
  scaled by 48/82 so all surface speeds match. See `drive.*`.
- **Safety:** the supervisor turns the motors off on a stale IMU (>20 ms) or a fall (>30°). The arming state
  machine owns the button and the leg sequence. See `control.*` and `arming.*`.

### Tuning (`include/robot_config.h`)

| Setting | Start | Meaning |
|---|---|---|
| `imuMount()` | identity | IMU orientation on the robot |
| `WHEEL_DRIVE_FLIP` | `false` | whether a + command pushes the robot out (false) or in (true) |
| `motorReverse` / `encReverse` | in `motor_config.h` | per-motor direction / encoder sign |
| `kp`, `kd` | 1/15, 0 | balance stiffness and damping |
| `KYAW` | 0 | spin damping (try ~0.002 if it slowly rotates) |
| `userMax` | 0.3 | how hard full stick pushes |
| `ROBOT_SLEW_PER_SEC` | 20 | command ramp, 0 → 100% in 50 ms |
| `ARM_MAX_TILT_DEG` | 5 | how upright it must be to start |
| `LEG_UP_US`, `LEG_DOWN_US` | 1500 | leg servo positions; measure with `leg_servo_test` |

## Controller (ESP32-C3)

### Wiring

| Part | Pin | ESP32-C3 |
|---|---|---|
| OLED | VCC | 3V3 |
| OLED | GND | GND |
| OLED | SCK | GPIO7 |
| OLED | SDA | GPIO6 |
| Joystick | VDD | GPIO4 (driven high by the firmware; `PIN_JOY_PWR`) |
| Joystick | GND | GND |
| Joystick | VRx | GPIO0 (ADC1) |
| Joystick | VRy | GPIO1 (ADC1) |
| Joystick | SW | GPIO10 |

Avoid GPIO3/4/5/18/19 (onboard LEDs) and GPIO9 (BOOT button). The OLED is at I2C address `0x3C`.

### Controls

The stick button is shared with the robot (short press = start/stop, 1 s hold = raise legs), so screen modes
change only on a **3 s hold**.

| Mode | Short press | Hold 3 s | Sent to the robot |
|---|---|---|---|
| LIVE | robot start/stop | next mode | stick + button |
| TRACE | clear trace | next mode | centered stick, no button |
| CALIBRATE | advance step (1: capture center, 2: finish sweep and save) | next mode | centered stick, no button |

- Modes cycle LIVE → TRACE → CALIBRATE → LIVE.
- Calibration is saved to flash (NVS) and survives reflashing.
- Only LIVE mode drives the robot. The other modes keep the link alive with a centered stick, so the robot keeps
  balancing but doesn't move.
- The deadzone (`DEADZONE = 0.15`) is always on. Turning on the OLED shifts the stick center by about 0.1, which
  the deadzone covers.
- Serial output (115200) at 10 Hz: `X <mV> Y <mV> | nx <..> ny <..> | btn <0|1>`.

`upload_port` / `monitor_port` are `/dev/ttyUSB0` (WSL/Linux). Leave **USB CDC On Boot** disabled: the board talks
through the CH340 (UART0).

## Using the boards from WSL2

WSL2 doesn't see USB devices by itself; [usbipd-win](https://github.com/dorssel/usbipd-win) passes them through.

| Board | USB chip | VID:PID | WSL device |
|---|---|---|---|
| Controller (C3) | CH340 | 1a86:7523 | `/dev/ttyUSB0` |
| Robot (S3) | CH343 | 1a86:55d3 | `/dev/ttyACM0` |

**One-time setup:**
1. In Windows PowerShell as Administrator:
   ```powershell
   winget install usbipd
   usbipd list                  # note each board's BUSID, e.g. 4-4
   usbipd bind --busid 4-4
   ```
2. In WSL, add yourself to the serial group (`uucp` on Arch, `dialout` on Debian/Ubuntu):
   ```bash
   sudo usermod -aG uucp $USER
   ```
3. Run `wsl --shutdown` from Windows, then reopen WSL.

**Each session:** attach the board. Binding alone isn't enough.
```powershell
usbipd attach --wsl --busid 4-4      # or add --auto-attach to keep it attached
```
- `usbipd list` should show **Attached**, not just Shared.
- The attachment is lost when you unplug the board, run `wsl --shutdown`, or reboot.
- The BUSID can change when you use a different USB port.

## Safety notes

- Lift the robot (wheels off everything) for any motor test, and keep a hand near the battery connector.
- The motors start coasting at boot. The DRV8871 IN pins stay low through a reset, which was checked with a meter on
  M3. 10k pull-downs from each IN pin to GND add margin.
- **Don't flash old servo-demo firmware** (from history before commit `c68c5df`) onto the wired robot. It drives
  GPIO17, which is now Motor 2's encoder.

## Troubleshooting

| Symptom | Cause / fix |
|---|---|
| No `/dev/ttyUSB*` / `/dev/ttyACM*` in WSL | Bound ("Shared") but not attached: run `usbipd attach --wsl --busid <id>`. Re-check the BUSID after replugging. |
| `Permission denied` on the serial port | Your user isn't in `uucp`/`dialout`. Add it, then restart WSL. |
| Upload can't connect to the chip | Hold **BOOT**, tap **RESET**, release BOOT, retry. If the board still never answers, even in download mode and on the native USB port, the chip is likely damaged. |
| Motor self-test: "0 counts" | Motor didn't turn: check battery, DRV GND → S3 GND, and the IN jumpers. Turned: check encoder 3V3/GND (its LED should be lit) and A/B. |
| Self-test: "same sign both ways", one direction at full speed | One IN line isn't reaching the driver (loose jumper, or a bad GPIO). Swapping the IN wires at the driver end shows which side is at fault. |
| Encoder counts down going forward | Flip that motor's `encReverse`. |
| Robot prints "can't start: not upright" | It must be within `ARM_MAX_TILT_DEG` of level. If it reads tilted while level, the IMU mount is wrong (`imu_monitor`). |
| Robot log shows `joy=stale` | Wrong `RECEIVER_MAC`, a different Wi-Fi channel, or the controller isn't in LIVE mode. |
| `IMU not found` | Check SDA 1 / SCL 2, power, and that CS is **unconnected**. |
| OLED glitches or freezes | Set `OLED_I2C_HZ` to `100000` in `src/controller/main.cpp`. |
| OLED dot moves the wrong way | Flip `INVERT_X` / `INVERT_Y` in `src/controller/main.cpp`. |
| `.sconsign...dblite: No such file or directory` | The VS Code PlatformIO extension cleared `.pio/build` mid-build. Run it again. |

## Code layout

```
include/            pin maps and tunables: motor_config.h, imu_pins.h, robot_config.h, joystick_packet.h
lib/balance/        pure C++, unit-tested on the PC: tilt filter, PD balance, mix/budget, supervisor,
                    drive (3-wheel mixing), arming (start/stop + leg sequence), servo_map
lib/motor/          pure C++: DRV8871 command math, slew limit, encoder/RPM math
lib/motordriver/    MotorDriver: one DRV8871 on two LEDC PWM pins
lib/quadenc/        QuadEncoder: hardware (PCNT) x4 quadrature counting
lib/servoleg/       LegServos: three servos on the MCPWM peripheral (LEDC is full with the motors)
lib/icm42688/       ICM-42688-P driver (I2C/SPI detect, 1 kHz, glitch filter)
src/<env>/          one firmware per PlatformIO environment (table above)
test/               test_balance, test_drive, test_motor (native); test_imu (on the S3)
```
