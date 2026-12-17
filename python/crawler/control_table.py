#
#   Crawler STM32 control table (Bioloid / Dynamixel 1.0 device 140)
#
#   One definition, used by the STM32 firmware and by the Pi. The Pi's copy is
#   python/crawler/control_table.py and must stay identical to this file
#   (python/tests/test_control_table.py checks it). Plain constants only, so
#   MicroPython and CPython can both import it.
#
#   Multi-byte values are little-endian. The sensor block (SENSOR_BLOCK_START,
#   SENSOR_BLOCK_LENGTH) is laid out so the Pi reads everything in one READ.
#
#   Modes (TABLE_MODE), decided by the STM32 alone:
#     RC          no mission running: the RC receiver drives (neutral if no signal)
#     STOPPED     a mission is open but paused, the URC link was lost, or the Pi's
#                 commands stopped coming: throttle neutral, steering centred
#     AUTONOMOUS  the mission is running and the Pi's commands are fresh: the
#                 Pi's speed and steering drive
#
#   The URC's packets come in on the ESP32's UART and are passed to the Pi through
#   two mailbox addresses:
#     READ  URC_RX, n bytes: the first byte is how many bytes follow (0..n-1);
#           they are the next bytes of newline-terminated JSON lines from the URC.
#     WRITE URC_TX, bytes: appended to what goes to the ESP32 (and on to the URC).
#

MODEL_NUMBER = 17165          # 13 + 67 * 256, as the old firmware had it
FIRMWARE_VERSION = 2
DEVICE_ID = 140

# -- identity (read only) --
TABLE_MODEL_NUMBER = 0        # u16
TABLE_FIRMWARE_VERSION = 2    # u8
TABLE_ID = 3                  # u8
TABLE_BAUD_RATE = 4           # u8
TABLE_RETURN_DELAY_TIME = 5   # u8
TABLE_STATUS_RETURN_LEVEL = 16  # u8
TABLE_LED = 25                # u8, writable

# -- sensor block (read only) --
TABLE_IMU_PITCH = 26          # i16, centidegrees
TABLE_IMU_ROLL = 28           # i16, centidegrees
TABLE_IMU_YAW = 30            # i16, centidegrees, -18000..18000 (BNO085 RVC)
TABLE_FRONT_RANGE = 32        # u16, mm (VL6180X, bumper); 0xFFFF: no reading
TABLE_BACK_LEFT_RANGE = 34    # u16, mm (VL53L1X)
TABLE_BACK_CENTER_RANGE = 36  # u16, mm
TABLE_BACK_RIGHT_RANGE = 38   # u16, mm
TABLE_ENCODER = 40            # u32, raw counts; wraps at 2**31 (TIM5 period)
TABLE_MODE = 44               # u8, MODE_*
TABLE_VOLTAGE = 45            # u8, electronics battery, decivolts (0: not measured)
TABLE_DESIRED_SPEED = 46      # i8, -100..100, writable: the Pi's throttle command
TABLE_DESIRED_STEERING = 47   # i8, -100..100, writable: the Pi's steering command (+: right)
TABLE_RC_STEERING_US = 48     # u16, the receiver's steering pulse, us (0: no signal)
TABLE_RC_THROTTLE_US = 50     # u16, the receiver's throttle pulse, us
TABLE_TIME_MS = 52            # u32, STM32 time.ticks_ms() when this block was sampled (wraps at 2**30)
TABLE_SEQUENCE = 56           # u16, +1 every control cycle (50 Hz)
TABLE_FLAGS = 58              # u8, FLAG_*
TABLE_URC_STATE = 59          # u8, URC_STATE_*: what the URC last said about the mission
TABLE_URC_RX_COUNT = 60       # u16, bytes from the URC waiting in the mailbox
TABLE_IMU_AGE_MS = 62         # u8, ms since the IMU reading (255: 255 or more)
TABLE_RANGE_AGE_MS = 63       # u8, ms since the front range reading
TABLE_STEERING_OUT_US = 64    # u16, the pulse sent to the steering servo
TABLE_THROTTLE_OUT_US = 66    # u16, the pulse sent to the ESC

SENSOR_BLOCK_START = 26
SENSOR_BLOCK_LENGTH = 42      # 26..67
SENSOR_BLOCK_FORMAT = '<hhhHHHHLBBbbHHLHBBHBBHH'

# -- settings (writable) --
TABLE_SPEED_LIMIT = 70        # u8, percent of full throttle the STM32 lets through (default 100)
TABLE_COMMAND_TIMEOUT_MS = 71  # u8, x10 ms: stop if the Pi's commands are older (default 25: 250 ms)
TABLE_LINK_TIMEOUT_S = 72     # u8, s: stop if the URC hasn't been heard (default 6; 0: off)
TABLE_URC_EVENT = 73          # u8, write only in effect: a URC_STATE_* from a web URC, which talks
                              # to the Pi over WiFi and so never passes the ESP32. The Pi writes it
                              # for web URCs' MISSION-STARTED / -STATUS / -ENDED; it sets the state
                              # just as the same packet from the ESP32 would. (Reads back the last.)

TABLE_SIZE = 80

# -- mailbox --
URC_RX = 100                  # READ: [count, bytes...]
URC_TX = 101                  # WRITE: bytes for the URC
MAILBOX_CHUNK = 240           # the most bytes to move in one READ or WRITE

# -- values --
MODE_AUTONOMOUS = 0
MODE_STOPPED = 1
MODE_RC = 2
MODE_NAMES = ('AUTONOMOUS', 'STOPPED', 'RC')

URC_STATE_IDLE = 0            # no mission (MISSION-ENDED, or none yet)
URC_STATE_PAUSED = 1          # MISSION-STARTED, or MISSION-STATUS paused
URC_STATE_GO = 2              # MISSION-STATUS not paused

FLAG_IMU_OK = 0x01            # an IMU reading in the last 100 ms
FLAG_FRONT_RANGE_OK = 0x02
FLAG_BACK_RANGES_OK = 0x04    # all three rear sensors are working
FLAG_URC_LINK_OK = 0x08       # the URC was heard within the link timeout
FLAG_COMMAND_FRESH = 0x10     # the Pi's last command is within the command timeout
FLAG_RC_SIGNAL = 0x20         # receiver pulses in the last 100 ms
FLAG_HELLO_SEEN = 0x40        # a HELLO has been heard: the link timeout is in force

NO_RANGE = 0xFFFF
