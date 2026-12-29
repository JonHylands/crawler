#
#   Crawler STM32F405 (WeAct core): 50 Hz motion control, sensors, and the Pi and URC links
#
#   UART1  the Pi: Bioloid device 140 (bus_device.py, control_table.py)
#   UART4  the XIAO ESP32-S3 bridge (urc_peer): the URC's JSON lines (urc_link.py)
#   UART6  BNO085 in RVC mode (imu.py)
#   I2C2   front VL6180X (bumper) and three rear VL53L1X
#
#   This file builds the hardware; the control loop is crawler_board.py.
#
#   To flash it: python3 -m crawler.flash (python/crawler/flash.py)
#

import micropython
from machine import Pin, ADC, I2C

from bus_device import BusDevice
from urc_link import URCLink
from encoder import Encoder
from servo_decoder import DecoderTimer, ServoDecoder
from servo import ServoTimer, Servo
from laser import LaserRangeSensor, setup_all
from imu import BNO085_IMU
from crawler_board import CrawlerBoard

# Ports
I2C_PORT = 2
IMU_UART_PORT = 6
RPI_UART_PORT = 1
URC_UART_PORT = 4

# Quadrature Encoder on motor
ENCODER_A_PIN = 'A0'
ENCODER_B_PIN = 'A1'

# RC Receiver
RADIO_STEERING_PIN = 'A2'
RADIO_MOTOR_PIN = 'A3'
RADIO_TIMER = 2
RADIO_STEERING_CHANNEL = 3
RADIO_MOTOR_CHANNEL = 4

# ADC for electronics battery
BATTERY_VOLTAGE_PIN = 'A5'
# Volts at the battery per volt at the pin: R1 (10K) over R2 (5K) on the main board, after the main
# switch. From the board's design: check it against a meter. None: it isn't read, and the table says 0.
BATTERY_DIVIDER = 3.0

# PWM Out for steering and motor control
STEERING_SERVO_PIN = 'A6'
MOTOR_CONTROL_PIN = 'A7'
PWM_TIMER = 3
PWM_STEERING_CHANNEL = 1
PWM_MOTOR_CHANNEL = 2

# ToF LIDAR, as Crawler's board wires them (J6-J9). C14 and C15: see crystal_pin.py. C13 is also
# the STM32 board's button.
FRONT_LIDAR_SHUTDOWN_PIN = 'C0'
FRONT_LIDAR_ADDRESS = 0x30
BACK_LEFT_LIDAR_SHUTDOWN_PIN = 'C13'
BACK_LEFT_LIDAR_ADDRESS = 0x31
BACK_CENTER_LIDAR_SHUTDOWN_PIN = 'C14'
BACK_CENTER_LIDAR_ADDRESS = 0x32
BACK_RIGHT_LIDAR_SHUTDOWN_PIN = 'C15'
BACK_RIGHT_LIDAR_ADDRESS = 0x33


def make_board():
    urc = URCLink(URC_UART_PORT)
    device = BusDevice(RPI_UART_PORT, urc)
    encoder = Encoder(Pin(ENCODER_A_PIN, Pin.IN), Pin(ENCODER_B_PIN, Pin.IN))
    decoder_timer = DecoderTimer(RADIO_TIMER)
    steering_decoder = ServoDecoder(Pin(RADIO_STEERING_PIN, Pin.IN), decoder_timer, RADIO_STEERING_CHANNEL)
    motor_decoder = ServoDecoder(Pin(RADIO_MOTOR_PIN, Pin.IN), decoder_timer, RADIO_MOTOR_CHANNEL)
    servo_timer = ServoTimer(PWM_TIMER)
    steering_servo = Servo(Pin(STEERING_SERVO_PIN, Pin.OUT), servo_timer, PWM_STEERING_CHANNEL)
    motor_servo = Servo(Pin(MOTOR_CONTROL_PIN, Pin.OUT), servo_timer, PWM_MOTOR_CHANNEL)
    steering_servo.position(1500)
    motor_servo.position(1500)
    imu = BNO085_IMU(IMU_UART_PORT)
    i2c = I2C(I2C_PORT)
    front_range = LaserRangeSensor('Front', i2c, FRONT_LIDAR_ADDRESS, FRONT_LIDAR_SHUTDOWN_PIN,
                                   LaserRangeSensor.LASER_SENSOR_VL6180X)
    back_ranges = [
        LaserRangeSensor('Back Left', i2c, BACK_LEFT_LIDAR_ADDRESS, BACK_LEFT_LIDAR_SHUTDOWN_PIN,
                         LaserRangeSensor.LASER_SENSOR_VL53L1X),
        LaserRangeSensor('Back Center', i2c, BACK_CENTER_LIDAR_ADDRESS, BACK_CENTER_LIDAR_SHUTDOWN_PIN,
                         LaserRangeSensor.LASER_SENSOR_VL53L1X),
        LaserRangeSensor('Back Right', i2c, BACK_RIGHT_LIDAR_ADDRESS, BACK_RIGHT_LIDAR_SHUTDOWN_PIN,
                         LaserRangeSensor.LASER_SENSOR_VL53L1X),
    ]
    setup_all([front_range] + back_ranges)

    read_battery = None
    if BATTERY_DIVIDER:
        battery = ADC(Pin(BATTERY_VOLTAGE_PIN))

        def read_battery():
            volts = battery.read_u16() * (3.3 / 65535) * BATTERY_DIVIDER
            return max(0, min(255, int(volts * 10 + 0.5)))

    board = CrawlerBoard(urc, device, encoder, steering_decoder, motor_decoder, steering_servo, motor_servo,
                         imu, front_range, back_ranges, read_battery)
    print('Crawler STM32 ready: front range {}, rear ranges {}'.format(
        front_range.working, [s.working for s in back_ranges]))
    return board


micropython.alloc_emergency_exception_buf(100)

board = make_board()
try:
    board.run()
finally:
    # Whatever stopped the loop (an exception, Ctrl-C): leave the motor stopped.
    board.stop_outputs()
