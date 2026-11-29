# 🤖 Faizy CAR – Autonomous RC Robot

A Raspberry Pi 5 robot car with a 360° RPLIDAR A1. You can drive it from your phone, let it avoid obstacles by itself, or send it to a GPS point. It also responds to hand swipes and claps.

---

## ✨ Features

- **Phone control** – a web dashboard with a live radar, camera video, a drive pad and status
- **Autonomous mode** – avoids obstacles using the 360° LiDAR
- **Waypoint mode** – drives to a GPS location (NEO-M9N)
- **AI camera** – object detection with the Raspberry Pi AI Camera (IMX500)
- **Gesture control** – hand swipes over the APDS-9960 change the mode
- **Clap to stop** – a MAX9814 microphone acts as a sound e-stop
- **Battery protection** – slows down when the battery is low and stops when it is critical
- **Safety stops** – stops if commands stop arriving or the LiDAR fails

---

## 🧰 Hardware

| Part | Purpose |
|---|---|
| Raspberry Pi 5 | Main controller |
| RPLIDAR A1 (USB) | 360° obstacle detection |
| L298N motor driver + 2 DC motors | Drive |
| Raspberry Pi AI Camera (IMX500) | Object detection + video |
| u-blox NEO-M9N GPS (UART) | Position for waypoint mode |
| APDS-9960 (I2C) | Gesture sensor |
| MAX9814 microphone | Clap detection |
| MCP3008 ADC (SPI) | Reads microphone and battery voltage |
| XW LiPo 2S 7.4 V 7000 mAh | Battery |
| HW-688 buck converter | 5 V supply for the Pi |
| Fuse F1 (7.5 A) + switch SW1 | Protection and power switch |

---

## 📁 Project Structure

```
rc_robot/
├── config.py        # All pins and settings (change things here only)
├── gpio.py          # Finds the right GPIO chip automatically (gpiochip15 on the Pi 5)
├── motors.py        # L298N motor control with PWM speed
├── lidar.py         # RPLIDAR A1 – front / left / right zones
├── gps.py           # NEO-M9N GPS over UART
├── gesture.py       # APDS-9960 hand swipes
├── microphone.py    # MAX9814 via MCP3008 – clap = stop
├── camera.py        # AI Camera object detection + video stream
├── battery.py       # LiPo voltage (MCP3008 CH1) + Pi 5 V check
├── navigation.py    # Autonomous logic (obstacle avoidance, GPS waypoint)
├── main.py          # Runs everything + web server  ← run this
├── both_test.py     # Quick test: both wheels forward, then backward
├── setup.sh         # Installs libraries, enables I2C/SPI/UART (run once)
└── web/
    └── index.html   # Phone dashboard
```

Every module except `config.py`, `gpio.py` and `navigation.py` can be run on its own for testing.

---

## 🚀 Getting Started

### 1. Install

Copy the `rc_robot` folder to the Pi (for example, the Desktop). Then open a terminal (in Thonny: **Tools → Open system shell**) and run:

```bash
cd ~/Desktop/rc_robot && bash setup.sh
sudo reboot
```

### 2. Test each part

Test one at a time (in Thonny, open the file and press **Run**), in this order:

1. `battery.py`
2. `motors.py`
3. `lidar.py`
4. `gesture.py`
5. `microphone.py`
6. `camera.py`
7. `gps.py` (do this outside so it can see the sky)
8. `main.py`

### 3. Run the robot

```bash
python3 main.py
```

The shell prints an address like `http://<pi-ip>:5000`. Open it on a phone that is on the **same Wi-Fi**.

---

## 📱 Web API

| Action | Endpoint |
|---|---|
| Drive | `/cmd/forward`, `/cmd/backward`, `/cmd/left`, `/cmd/right`, `/cmd/stop` (optional `?speed=70`) |
| Tank drive | `/drive?l=60&r=60` (each from -100 to 100) |
| Change mode | `/mode/manual`, `/mode/auto`, `/mode/waypoint`, `/mode/stop` |
| Set GPS target | `/waypoint?lat=51.7520&lon=-0.2400` or `/waypoint?here=1` |
| Video (MJPEG) | `/video` |
| Status (JSON) | `/status` |
| LiDAR scan (JSON, 360 values in cm) | `/scan` |

> **Manual mode safety:** the robot stops if no command arrives for 1 second. The dashboard repeats the command while a button is held. If your own app sends only one command per press, set `MANUAL_TIMEOUT = 0` in `config.py`.

---

## ✋ Gestures and Sound

| Input | Action |
|---|---|
| Swipe UP | Auto mode |
| Swipe DOWN | Stop |
| Swipe LEFT | Manual mode |
| Swipe RIGHT | Waypoint mode |
| Loud clap | Stop |

Gesture mapping can be changed in `config.py`. Tune `CLAP_THRESHOLD` by running `microphone.py` and watching the values.

---

## 📡 LiDAR

- Plug the RPLIDAR A1 USB adapter into any USB port. It appears as `/dev/ttyUSB0`.
- Run `lidar.py` and hold your hand in front of the robot. The **Front** value should drop.
- If **Left** or **Right** drops instead, change `LIDAR_ANGLE_OFFSET` in `config.py` (try `90`, `180` or `270`).
- If the LiDAR stops sending data, AUTO and WAYPOINT modes pause the motors for safety.
- The dashboard shows a live radar view of the scan.

---

## 🔋 Power

**Battery:** XW LiPo 2S 7.4 V 7000 mAh, protected by a 7.5 A fuse (F1) and switch (SW1).

**Pi supply (HW-688 buck converter):**
- **Input:** blue terminal next to the 100 µF 50 V capacitor (battery, after F1 and SW1)
- **Output:** USB-A port → USB-A to USB-C cable → Pi 5 power port
- **Common ground:** wire from the HW-688 output GND (blue terminal by the 470 µF capacitor) to Pi GND (pin 6), so the Pi and the L298N share ground

> ⚠️ Before connecting the Pi, check the HW-688 output with a multimeter. It must read **5.0–5.2 V**.

**Battery voltage sense (voltage divider):**

```
Battery + ── R1 (20 kΩ) ──┬── MCP3008 CH1
                          │
                     R2 (10 kΩ)
                          │
                         GND
```

| Battery voltage (for 5 s) | Behaviour |
|---|---|
| ≤ 7.0 V | Warning, robot drives slower |
| ≤ 6.6 V | Robot stops and stays stopped |

Always charge with a LiPo **balance** charger.

---

## 🛠️ Troubleshooting

### "Camera off – No camera found"
1. Power off the Pi. Re-seat the ribbon cable at both ends (camera and the Pi CAM/DISP port). On the Pi 5 connector, the metal contacts face the board.
2. Power on and run:
   ```bash
   rpicam-hello --list-cameras
   ```
3. It should list `imx500`. If nothing is listed, the cable or port is the problem.
4. If the camera is listed but AI detection fails:
   ```bash
   sudo apt install -y imx500-all
   sudo reboot
   ```

### Battery shows "Check wiring" or 9.9 V
9.9 V is the highest value the ADC can show. Either:
- the MCP3008 is not answering – check DIN, DOUT, CLK, CS, 3.3 V and GND, **or**
- CH1 is getting more than 3.3 V – R1 and R2 are probably swapped.

### Wheels not moving
Run `both_test.py` to check that both wheels go forward, then backward. If one goes the wrong way, swap that motor's two wires on the L298N.

---

## 👥 Authors

Aarthi and Faizal – BEng Robotics & Artificial Intelligence, University of Hertfordshire.
