# =====================================================================
#  config.py  -  ALL settings for the robot are in this one file.
#  Pin numbers are BCM GPIO numbers (the header pin number is in the comment).
#
#  Hardware now:  2 x 15 A motor drivers + RPLIDAR A1 + AI camera +
#                 gesture sensor + microphone. (No GPS, no ultrasonic,
#                 no battery sensing.)
# =====================================================================

# ---------------- motor drivers (15 A, one per side) ------------------
# Pin numbers are BCM GPIO numbers (header pin in the comment).
ENA = 12   # pin 32  (driver PWM terminal)
IN1 = 17   # pin 11
IN2 = 27   # pin 13
IN3 = 22   # pin 15
IN4 = 5    # pin 29
ENB = 13   # pin 33  (driver PWM terminal)

PWM_FREQ = 1000      # Hz
MIN_DUTY = 35        # % - below this the motors only hum, so speeds are scaled from here

# ---- THE ONLY PLACE TO FIX WHEEL DIRECTIONS (all modes use these) ----
# Which Pi pin makes which wheel turn which way. This is what your car
# really does (result of motor_test.py on the real car, 27 Nov). If you ever re-wire, run
# motor_test.py - it asks what each pin does and writes these lines.
#   "forward" = the way the LiDAR / front of the car faces.
LEFT_FWD_PIN = 5       # this pin ON -> LEFT wheels turn forward   (GPIO5,  pin 29)
LEFT_BACK_PIN = 17     # this pin ON -> LEFT wheels turn backward  (GPIO17, pin 11)
RIGHT_FWD_PIN = 22     # this pin ON -> RIGHT wheels turn forward  (GPIO22, pin 15)
RIGHT_BACK_PIN = 27    # this pin ON -> RIGHT wheels turn backward (GPIO27, pin 13)

# ---- HOW THE SPEED IS SET (motor_test.py fills this in for you) ----
#   "common"   : both driver PWM pins get the same speed (the faster side). SAFE - always moves.
#   "per_side" : LEFT_EN_PIN / RIGHT_EN_PIN each get their own side's speed (can steer smoothly).
#   "full"     : the driver ignores its PWM pin, so the wheels always run at full speed.
SPEED_MODE = "common"
LEFT_EN_PIN = 12       # only used when SPEED_MODE = "per_side"
RIGHT_EN_PIN = 13      # only used when SPEED_MODE = "per_side"

# ---- BOTH wheels going the SAME way (forward / backward) ----
# On this car, switching on both "forward" pins (or both "backward" pins) at the
# same moment makes the drivers stop (nothing moves), but spins and one-side moves work.
#   "slice"  : the two sides take turns, 100 times a second, so the two pins are never
#              ON together. Both wheels turn (about half power each). USE THIS.
#   "static" : switch both on together (only use this if the wiring is fixed).
SAME_DIRECTION_MODE = "slice"

DRIVE_SPEED = 60     # normal forward speed (0-100)
TURN_SPEED = 60      # speed used when spinning on the spot
SLOW_SPEED = 45      # speed when something is getting close

# ---------------- RPLIDAR A1 (USB) ------------------------------------
LIDAR_PORT = "/dev/ttyUSB0"
LIDAR_BAUD = 115200
LIDAR_ANGLE_OFFSET = 180   # your LiDAR is mounted facing BACKWARDS: every reading is turned round 180 deg here.
                           # This ONE number fixes the map, Front/Left/Right, obstacle stop and navigation.
                           # (If you ever mount it the normal way, set it back to 0.)
                           # front of the car, try 90, 180 or 270 (lidar.py test)
LIDAR_FLIPPED = False      # True if Left and Right are the wrong way round
LIDAR_MIN_CM = 12          # ignore anything closer than this (too close to read)
LIDAR_FRONT = (-25, 25)    # degrees
LIDAR_RIGHT = (25, 90)
LIDAR_LEFT = (-90, -25)

# ---------------- obstacle limits (AUTO mode) --------------------------
STOP_DIST = 25       # cm - closer than this in front: back up and turn
SLOW_DIST = 60       # cm - closer than this in front: slow down and steer away
SIDE_DIST = 20       # cm - closer than this on a side: steer away from that side

# ---------------- MANUAL driving (WASD on the web page) ----------------
MANUAL_BLOCK_CM = 3    # forward / back is blocked if the car's edge is closer than this to something (cm)
                       # 0 = never block. The page shows "blocked in front" when it happens.
MANUAL_TIMEOUT = 1.0   # s - stop if no command arrives for this long (0 = never)

# ---------------- A to B (LiDAR only) ---------------------------------
# Point A = where you put the car. Point B = the object in front of it.
A2B_STOP_CM = 30       # stop this far from point B
A2B_SLOW_CM = 80       # slow down from this distance
A2B_MAX_TIME = 20      # seconds - always stop after this
A2B_START_DELAY = 3    # seconds to wait before driving (to step away)
A2B_STEER_GAIN = 0.15  # how hard it steers to stay in the middle
A2B_MAX_STEER = 15     # biggest wheel speed difference
A2B_SIDE_LIMIT = 120   # cm - use the side walls only if they are closer than this

# ---------------- APDS-9960 gesture sensor (I2C1) ---------------------
I2C_BUS = 1          # GPIO2 SDA (pin 3) / GPIO3 SCL (pin 5)
APDS_ADDR = 0x39
# What each hand swipe does (if UP/DOWN or LEFT/RIGHT feel swapped, swap the words).
GESTURE_ACTIONS = {
    "UP": "auto",        # drive by itself and avoid obstacles
    "DOWN": "stop",      # stop the robot
    "LEFT": "manual",    # back to keyboard / phone control
    "RIGHT": "a2b",      # A to B run
}

# ---------------- MAX9814 mic via MCP3008 (SPI0) ----------------------
MIC_SPI_BUS = 0      # MOSI pin 19, MISO pin 21, SCLK pin 23
MIC_SPI_DEV = 0      # CE0 pin 24
MIC_CHANNEL = 0      # mic OUT -> MCP3008 CH0

# The microphone only reacts to two things: a CLAP and an ALARM tone.
# Talking, music, motors, knocks and bumps are ignored.
# Run microphone.py to see WHY a sound was ignored, then tune these.
#
# ---- CLAP (a sudden, short, sharp sound) ----
CLAP_THRESHOLD = 400    # peak-to-peak level (0-1023) a clap must reach. HIGHER = less sensitive
CLAP_FLOOR_RATIO = 1.5  # ...and it must be this many times louder than the background noise
CLAP_RISE_RATIO = 3.0   # it must jump up this fast (3x louder than the 20 ms before)
CLAP_MAX_SECONDS = 0.15 # a clap is over within this time. Longer = speech/music/motor
CLAP_MIN_ROUGH = 0.12   # claps are "sharp". Low thumps/knocks have a smaller number
CLAP_COUNT = 1          # 1 = one clap. 2 = two claps (much fewer false alarms)
CLAP_WINDOW = 1.2       # seconds in which the 2 claps must happen

# ---- ALARM (a steady, high beeping tone, like a smoke alarm) ----
ALARM_ON = True
ALARM_FREQ_MIN = 1500   # Hz - the alarm tone must be between these two pitches
ALARM_FREQ_MAX = 4500
ALARM_TONE_RATIO = 0.45 # how "pure" the tone must be (0-1). HIGHER = less sensitive
ALARM_MIN_LEVEL = 120   # the tone must reach this level (0-1023). HIGHER = less sensitive
ALARM_MIN_SECONDS = 0.5 # the tone must last this long (beeps are added together)

MIC_COOLDOWN = 0.8      # seconds - ignore new sounds for this long after one

# ---- the car's own noise (motors, gears, PWM whine) must not count ----
MIC_MUTE_AFTER = 0.5            # seconds - ignore the mic this long after the motors start,
                                # stop or change speed
MIC_ALARM_WHILE_DRIVING = False # False = no alarm detection while the motors are running

# ---------------- sound check (INSPECTION) -----------------------------
SOUND_CHECK_ON = True
SOUND_PAUSE_SECONDS = 10   # pause this long after a clap or alarm (0 = wait for Resume)
SOUND_COOLDOWN = 3         # s - ignore new sounds for this long

# ---------------- Raspberry Pi AI Camera (IMX500) ----------------------
CAMERA_ENABLED = True
CAMERA_MODEL = "/usr/share/imx500-models/imx500_network_ssd_mobilenetv2_fpnlite_320x320_pp.rpk"
CAMERA_SIZE = (640, 480)
CAMERA_LABELS = ["person"]  # the camera only shows / reacts to these things ([] = everything it knows)
MARKERS_ENABLED = False     # True = also look for coloured paper (Camera + LiDAR delivery button)

# ---------------- CAMERA + LiDAR DELIVERY (coloured paper) ---------------
# Tape a coloured A4 paper on a box at B, and another colour at A, at camera height.
# Colours you can use: "red", "orange", "yellow", "green", "blue", "pink"
MARKER_B_COLOUR = "blue"    # paper at point B (the delivery place)
MARKER_A_COLOUR = "green"   # paper at point A (home)
MARKER_MIN_AREA = 0.004     # smallest paper the camera accepts (part of the picture). Bigger = less false alarms
MARKER_STOP_CM = 20         # stop when the LiDAR says the front of the car is this close
MARKER_NEAR_AREA = 0.30     # ... or when the paper fills this much of the picture (A4 paper: about 45 cm away)
MARKER_CENTRE = 0.18        # paper further than this from the middle (-1..1) = turn towards it first
MARKER_TURN_PULSE = 0.18    # s - small turn, then stop and look again (sharp picture)
MARKER_LOOK_PAUSE = 0.35    # s - stand still this long between turns while searching
MARKER_SEARCH_TURNS = 2.0   # give up after spinning this many full circles without seeing the paper
MARKER_AVOID_DEG = 60       # obstacle (not the paper) in front: turn away this many degrees, then drive past it
MARKER_PAST_CM = 45         # ... drive this far to get past it
DETECT_THRESHOLD = 0.55   # min confidence for a detection
CAM_BLOCK_HEIGHT = 0.40   # object taller than 40% of the image = close
CAM_CENTRE_WIDTH = 0.40   # middle 40% of the image = "in front of the robot"

# ---------------- DELIVERY (LiDAR only) --------------------------------
# The car drives forward to the object in front (the "customer"), waits,
# turns round and drives back the same time.
SOUND_PAUSE_DELIVERY = False # True = a clap / loud noise also pauses a delivery
DELIVERY_CLOSE_ENOUGH_CM = 50  # blocked on the way but this close to B = arrived
DELIVERY_HAND_NEAR = 120     # gesture sensor proximity (0-255): a hand closer than this = "delivery done"
DELIVERY_WAIT_SECONDS = 30   # wait this long for a hand swipe / "Received" button
DELIVERY_STOP_CM = 30        # stop this far from the object at the destination
DELIVERY_TURN_SECONDS = 1.6  # how long to spin to turn round (about 180 deg).
                             # Test it and change until the car faces back.

# ---------------- THE CAR'S SIZE (for the LiDAR) ------------------------
# The LiDAR is on top of the car. Measure from the CENTRE of the LiDAR with a tape:
CAR_FRONT_CM = 40        # LiDAR centre -> the very FRONT of the car (the bin / nose)
CAR_BACK_CM = 12         # LiDAR centre -> the very BACK of the car
CAR_HALF_WIDTH_CM = 15   # LiDAR centre -> the OUTSIDE of a wheel (half of the car's width)
NOSE_RELATIVE = True     # Front / Left / Right distances are measured from the car's EDGE,
                         # not from the LiDAR centre (so 0 = touching)

# ---------------- DELIVERY TO A POINT YOU TAP ON THE MAP ---------------
# On the web page you tap point B on the map. The car turns and drives there
# and goes round obstacles. Position = estimated from the wheel commands (no GPS).
# Run  python3 calibrate.py once.  The map is built by the LiDAR - nothing to measure.
MAP_RES_CM = 5              # the map is made of squares this big (cm)
MAP_SIZE_CM = 1000          # the map covers this width / length (cm) around point A (5 m each way)
MAP_MAX_RANGE_CM = 400      # use LiDAR readings up to this far for the map (cm)
MAP_INFLATE_CM = 0          # keep the car's centre this far from walls when planning (cm). 0 = automatic
                            # (half the car's width + 4 cm). Bigger = safer, but needs wider gaps
MAP_MATCH_OK = 0.35         # a scan that fits the map at least this well corrects the car's position
MAP_ADD_OK = 0.45           # ... and at least this well is also added to the map (stops the map smearing)
ROUTE_CM_PER_SEC = 20       # how far the car drives in 1 second  (calibrate.py finds this)
ROUTE_DEG_PER_SEC = 90      # how many degrees it spins in 1 second (calibrate.py finds this)
ROUTE_TRIM = 0              # car drifts to the LEFT? make this bigger (try 3). drifts RIGHT? use -3
HOME_SETTLE_SECONDS = 1.0   # at the end, stand still this long so the LiDAR can find the real start point
HOME_TOLERANCE_CM = 12      # back at A when within this distance of the real start point
HOME_MAX_TRIES = 1          # drive the last bit again up to this many times
ROUTE_NEAR_CM = 25          # this close to the end: never turn round for it (no circling round the point)
ROUTE_TURN_TOL_DEG = 5      # pointing within this many degrees = good enough
ROUTE_FINAL_TOL_DEG = 10    # at A: facing the start direction within this = good enough
ROUTE_TURN_CHUNK_DEG = 40   # big turns are done in pieces of this size with a short stop in between,
ROUTE_TURN_PAUSE = 1.0      # ... so the LiDAR can check the direction (no getting lost in a U-turn)
LOST_WAIT_SECONDS = 6       # the scan does not fit the map: stand still up to this long to find the position
ROUTE_SLOW_TURN_DEG = 25    # last part of a turn is done in short pushes (no overshoot)
ROUTE_ARRIVE_CM = 10        # arrived when this close to B
ROUTE_WAYPOINT_CM = 15      # on the way: next corner of the path when this close to one
ROUTE_AVOID_CM = 10         # something this close to the FRONT of the car = go round it
ROUTE_SIDE_MARGIN_CM = 2    # keep this much space beside the car as well
ROUTE_SIDESTEP_CM = 35      # after turning away, drive this far to get past the obstacle
ROUTE_BACKUP_CM = 15        # no room to turn? back up this far first
ROUTE_REAIM_DEG = 20        # re-aim at B if the car points more than this away
ROUTE_MAX_AVOIDS = 8        # give up after going round this many obstacles
ROUTE_SPIN_CHECK = True     # turn on the spot only if nothing is touching the car
ROUTE_BLOCK_WAIT = 5        # s - cannot move: wait this long, then give up

# ---------------- RESEARCH: run timer ----------------------------------
STUDY_SAMPLE_SECONDS = 1     # one log line every second
SPEED_MPS_AT_100 = 0.50      # metres per second at speed 100. Measure it once:
                             # drive 2 m at speed 100, time it, change this number.

# ---------------- Web server ------------------------------------------
WEB_PORT = 5000
LOOP_HZ = 20          # control loop speed
