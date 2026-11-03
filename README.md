# ball-e — Joystick Calibration Monitor

ESP32-C3 firmware that reads a 2-axis analog joystick, calibrates it, and shows the result on an SSD1306 OLED. It also streams readings over serial.

## Hardware

- **MCU:** Ai-Thinker ESP-C3-12F dev board (ESP32-C3). USB goes through the onboard **CH340** USB-serial chip.
- **Display:** SSD1306 128x64 I2C OLED (GME12864), address `0x3C`
- **Input:** 5-pin analog joystick module

### Wiring

| Part     | Pin | ESP32-C3                  |
|----------|-----|---------------------------|
| OLED     | VCC | 3V3                       |
| OLED     | GND | GND                       |
| OLED     | SCK | GPIO7                     |
| OLED     | SDA | GPIO6                     |
| Joystick | VDD | 3V3 through a 2k resistor |
| Joystick | GND | GND                       |
| Joystick | VRx | GPIO0 (ADC1)              |
| Joystick | VRy | GPIO1 (ADC1)              |
| Joystick | SW  | GPIO10                    |

Avoid GPIO3/4/5/18/19 (onboard LEDs) and GPIO9 (BOOT button).

## Controls

Use the joystick's click button:

| Mode      | Short press                                         | Long press (>0.8 s) |
|-----------|-----------------------------------------------------|---------------------|
| LIVE      | Toggle deadzone on/off                              | Next mode           |
| TRACE     | Clear trace                                         | Next mode           |
| CALIBRATE | Advance step (1: capture center, 2: finish sweep and save) | Next mode    |

Modes cycle LIVE → TRACE → CALIBRATE → LIVE. Calibration is saved to flash (NVS) and survives reboots.

The serial output (115200 baud) is `x_mv,y_mv,nx,ny` at about 50 Hz. It works with the Arduino Serial Plotter.

## Building and uploading (PlatformIO)

```bash
pio run                 # build
pio run -t upload       # flash
pio device monitor      # serial monitor at 115200
```

If `pio` isn't on your PATH, use `~/.platformio/penv/bin/pio`.

`platformio.ini` sets `upload_port` and `monitor_port` to `/dev/ttyUSB0`, which is the port under WSL/Linux. To flash from Windows instead, change them to the board's COM port (e.g. `COM4`), or delete both lines to let PlatformIO find the port itself.

Leave **USB CDC On Boot** disabled. The board talks over USB through the CH340 (UART0), not the ESP32-C3's own USB pins.

## Using the board from WSL2

WSL2 doesn't see USB devices on its own. Use [usbipd-win](https://github.com/dorssel/usbipd-win) to pass the board through.

### One-time setup

In **Windows PowerShell as Administrator**:

```powershell
winget install usbipd
usbipd list                  # find "USB-SERIAL CH340" (VID:PID 1a86:7523) and note its BUSID, e.g. 4-4
usbipd bind --busid 4-4
```

In **WSL** (Arch uses the `uucp` group; Debian/Ubuntu use `dialout`):

```bash
sudo usermod -aG uucp $USER
```

Then run `wsl --shutdown` from Windows and reopen WSL.

### Each session

The board must be **attached**, not just bound:

```powershell
usbipd attach --wsl --busid 4-4
```

`usbipd list` should now show the device as **Attached** and not just **Shared**, and `/dev/ttyUSB0` should exist in WSL.

The attachment is lost when you unplug the board, run `wsl --shutdown`, or reboot Windows. To reattach automatically, leave this running:

```powershell
usbipd attach --wsl --busid 4-4 --auto-attach
```

## Troubleshooting

| Symptom | Cause / fix |
|---------|-------------|
| No `/dev/ttyUSB*` in WSL | The device is bound ("Shared") but not attached. Run `usbipd attach --wsl --busid <id>`. Repeat after replugging or restarting WSL. |
| `Permission denied` on `/dev/ttyUSB0` | Your user isn't in `uucp` (or `dialout`). Add it, then restart WSL. |
| `Could not open COM4 ... No such file or directory` | `upload_port` is set to a Windows port while you're running in WSL. Change it to `/dev/ttyUSB0`. |
| `.sconsign...dblite: No such file or directory` | The VS Code PlatformIO extension cleared `.pio/build` during a rebuild. Run the command again. |
| Upload can't connect to the chip | Hold **BOOT**, tap **RESET**, release BOOT, then retry the upload. |
| Garbled serial output | Baud mismatch. Use `pio device monitor`, which reads `monitor_speed = 115200`. |
| OLED glitches or freezes | Set `OLED_I2C_HZ` to `100000` in `src/joystick-calibration.ino`. |
| Dot moves the wrong way | Flip `INVERT_X` / `INVERT_Y` in `src/joystick-calibration.ino`. |
