

from pyb import Pin
from servo_decoder import DecoderTimer, ServoDecoder
import time
import micropython


micropython.alloc_emergency_exception_buf(100)

steering_pin = Pin(Pin.cpu.A2)
motor_pin = Pin(Pin.cpu.A3)

timer = DecoderTimer(2)
steering_decoder = ServoDecoder(steering_pin, timer, 3)
motor_decoder = ServoDecoder(motor_pin, timer, 4)

while True:
    print('Steering: {} Motor: {}'.format(steering_decoder.signal(), motor_decoder.signal()))
    time.sleep_ms(100)
