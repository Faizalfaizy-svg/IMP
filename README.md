# RC Robot - Raspberry Pi 4 Model B (final hardware)

Hardware: 2 x 15 A motor drivers, RPLIDAR A1, Pi AI camera, APDS-9960 gesture sensor,
MAX9814 microphone (MCP3008). No GPS, no ultrasonic, no battery sensor.

## What each file does
| File | What it does |
|---|---|
| `config.py` | ALL settings. Wheel directions are here (3 lines) |
| `gpio.py` | Finds the Pi GPIO chip by itself |
| `motors.py` | Drives the wheels. Run alone = quick 8-move test |
| `motor_test.py` | Asks what you see and tells you the 3 lines for `config.py` |
| `lidar.py` | RPLIDAR A1. Run alone = see Front / Left / Right distances |
| `camera.py` | AI camera. Run alone = prints what it sees |
| `gesture.py` | Hand swipes. Run alone = test |
| `microphone.py` | Detects ONLY a clap or an alarm tone. Run alone = shows why each sound was accepted or ignored |
| `navigation.py` | AUTO (avoid obstacles) and A to B brain |
| `a_to_b.py` | A to B on its own (without the web page) |
| `delivery.py` | Delivery: go, wait, turn round, come back |
| `mapper.py` | Builds the real map from the LiDAR, keeps the position right, plans the path |
| `route.py` | Map delivery: turn + drive along the path, go round obstacles |
| `lidar_check.py` | Makes the LiDAR's front = the car's front (saves LIDAR_ANGLE_OFFSET / LIDAR_FLIPPED) |
| `marker_nav.py` | Camera + LiDAR delivery: drive to a coloured paper at B, back to a coloured paper at A |
| `calibrate.py` | Measures cm per second and degrees per second for the map delivery |
| `sound_check.py` | Loud sound = pause + photo + log |
| `battery_study.py`, `battery_report.py` | Run timer + graph for the report |
| `main.py` | **RUN THIS.** Web page with W A S D inside it |
| `setup.sh` | Install libraries (once) |

## Step 1 - check the wheels (do this first)
1. Put the car on a box so the wheels are in the air. Stop `main.py`.
2. Run `motors.py`. "BOTH forward" must drive the car FORWARD, "spin left" must turn LEFT.
3. If anything is wrong, run `motor_test.py`. Part 1 switches each of the 4 direction pins on
   for 2 seconds and asks what you saw. Part 2 finds which driver PWM pin each side uses.
   It writes the result into `config.py` for you.
4. Run `motors.py` again to check.

Wheel directions are fixed ONLY in `config.py` (LEFT_FWD_PIN, LEFT_BACK_PIN,
RIGHT_FWD_PIN, RIGHT_BACK_PIN and SPEED_MODE).

On this car the two drivers stop if both "forward" pins (or both "backward" pins) are ON
at the same moment. So when BOTH wheels go the same way, `motors.py` makes the left and
right side take turns 100 times a second (`SAME_DIRECTION_MODE = "slice"` in `config.py`).
Both wheels turn, at roughly half power each. If the wiring is ever fixed, set it to `"static"`.

## Step 2 - check the LiDAR sides
Run `lidar.py`. Hand in front -> Front drops. Hand on the car's left -> Left drops.
If not, change `LIDAR_ANGLE_OFFSET` or `LIDAR_FLIPPED` in `config.py`.

## Step 3 - run everything
Run `main.py`. Open `http://<pi-ip>:5000` in the browser.
Keys: **W** forward, **S** back, **A** left, **D** right, **Space** stop.
Look at the "Mode and status" box. If a key does nothing, the box says why.
Examples: "blocked in front (12 cm)", "LiDAR not working", "manual - waiting for a key".

## Modes
- **manual** - W A S D. Forward is blocked if something is closer than `MANUAL_BLOCK_CM`.
- **auto** - drives by itself, avoids obstacles.
- **A to B** - waits 3 s, drives to the object in front, stops 30 cm from it.
- **delivery** - like A to B, then waits for a hand swipe or the Received button,
  turns round (`DELIVERY_TURN_SECONDS`) and drives back the same time.
- **stop** - motors off.

Swipes: UP = auto, DOWN = stop, LEFT = manual, RIGHT = A to B (change in `config.py`).
A CLAP or an ALARM tone = pause + photo (press Resume, or wait 10 s). Talking, music, motors and knocks are ignored. Test with `microphone.py` - it says why each sound was accepted or ignored. Too many false alarms? Raise `CLAP_THRESHOLD` or set `CLAP_COUNT = 2` (double clap).

## URLs for a phone app
`/drive?l=60&r=60` (-100..100), `/cmd/forward` `/cmd/backward` `/cmd/left` `/cmd/right` `/cmd/stop`,
`/mode/manual` `/mode/auto` `/mode/a2b` `/mode/delivery` `/mode/stop`, `/status`, `/video`.
Battery study: `/study/start?label=speed 60&v=7.9` and `/study/stop?v=7.2`
(v = battery volts measured with the multimeter).

## Logs
`logs/deliveries.csv`, `logs/sound_events.csv`, `logs/photos/`, `logs/battery_runs/`.


## Delivery to a point you tap on the map (real LiDAR map)

1. **Measure the car** (tape measure, from the CENTRE of the LiDAR) and set these in `config.py`:
   `CAR_FRONT_CM` (to the very front of the car / bin), `CAR_BACK_CM` (to the very back),
   `CAR_HALF_WIDTH_CM` (to the outside of a wheel).
2. Stop `main.py`, then run `python3 calibrate.py` once (same floor, same battery).
3. Put the car at A (point A = where the car stands when you start), run `python3 main.py` and open the page.
4. The **Delivery** card draws the REAL map from the LiDAR: black = walls and boxes, white = free floor,
   grey = not seen yet. Wait 2-3 seconds. To see more, drive the car round with W A S D - the map grows.
5. Tap a free place on the map for **B**. The yellow line is the path round the obstacles.
   "Cannot go to B" means B is on a wall/box, too close to one, outside the room, or there is no way to it.
6. Press **Start delivery to B**. The car waits 3 s, drives the path, and waits at B. Swipe a hand over the
   gesture sensor (or press **Received**) and it drives back to A.
7. If you pick the car up and put it somewhere else, press **New map here (car = A)**.

How it works: each LiDAR scan is added to the map and lined up with the map, which keeps the car's position
right (there are no wheel sensors). A\* search plans the path (`MAP_INFLATE_CM` = how far the car keeps from walls).
The LiDAR safety zone (yellow box) still stops / steers the car if something new appears.
Front / Left / Right numbers are measured from the EDGE of the car (0 = touching).
Every delivery is added to `logs/deliveries.csv`.

## "manual - blocked in front" and the car will not move
W A S D stops the car when the LiDAR sees something less than `MANUAL_BLOCK_CM` (8 cm) from the FRONT of the car.
The thing that blocks is drawn with a RED circle on the map. To drive away anyway: hold SHIFT while you press W/S,
or untick "Safety stop" under the W A S D keys. Check `CAR_FRONT_CM`, `CAR_BACK_CM`, `CAR_HALF_WIDTH_CM` in `config.py`
(measured from the centre of the LiDAR) - if they are too small, the car's own body can look like an obstacle.

## Delivery done
At B, hold your hand 2-5 cm over the gesture sensor (a swipe also works) or press **Received**.
The terminal prints `DELIVERY DONE - going back to point A`, the page shows it in the white banner above the map,
and the car drives back to A. If the hand is not noticed, lower `DELIVERY_HAND_NEAR` in `config.py` (try 80).

## The car hits things / the map looks wrong
Run `python3 lidar_check.py` first (box in front, then box on the right). If the LiDAR is mounted turned round,
the car looks for obstacles behind it while it drives forward. Check after: hand in front of the car -> "Front" goes down.

## Camera + LiDAR delivery (coloured paper)
1. Tape a **blue** A4 paper on a box at B and a **green** A4 paper on a box at A, at camera height
   (change `MARKER_B_COLOUR` / `MARKER_A_COLOUR` in `config.py`: red, orange, yellow, green, blue, pink).
   Use colours that are nowhere else in the area.
2. Check: the camera picture draws a white box "point B (blue)" around the paper.
3. Put the car near A, press **Camera + LiDAR delivery**. It turns until it sees the B paper, drives to it
   (the LiDAR stops it ~20 cm before the box and makes it go round anything else), and waits.
4. Hand over the gesture sensor (or **Received**) -> DELIVERY DONE -> it turns to find the A paper and drives back.

## Teach a route (A -> B) - the recommended way for the demo
1. Put the car on A. Press **1. Start at A (record)**.
2. Drive the car to B with W A S D, slowly, along the way you want. Stop on B.
3. Press **2. Save B here**. The route is saved in `saved_route.json` (kept after a restart).
4. Pick the car up, put it back on A **facing the same way as in step 1**.
5. Press **3. Go A -> B (saved route)**. The car drives your route and waits at B.
6. Hand over the gesture sensor -> DELIVERY DONE -> it drives back along the same route (facing forward)
   and at A spins to face the same way as at the start.

## Learn car body / smearing / person only
- **Learn car body**: move everything 40 cm away from the car and press it once. Close LiDAR readings that
  are the car itself (camera, posts, cables) are then ignored (saved in `car_body.json`).
- The map only adds a scan when it lines up with what is already there, so it does not smear when the
  wheels slip. During a delivery the map is not changed, it is only used to find the car.
- The camera only shows / reacts to people (`CAMERA_LABELS` in `config.py`). Coloured paper is off
  (`MARKERS_ENABLED = False`).
