"The robot Crawler, with an STM32F405 on its board. At the prompt: Robot show. Robot stop
puts the servos in the middle, and leaves them there."!

Object subclass: #Main
    instanceVariableNames: ''!

Smalltalk at: #Robot put: nil!

!Main class methodsFor: 'startup'!
start
    "Say what is connected to which pins, and start the robot."

    Robot := Crawler new
        initialize;
        master: (UART tx: #B6 rx: #B7 baud: 921600) urc: (UART tx: #C10 rx: #C11 baud: 1000000);
        steeringServo: (PWM servo: #A6) throttleServo: (PWM servo: #A7);
        steeringInput: (PulseInput servo: #A2) throttleInput: (PulseInput servo: #A3);
        encoder: (Encoder a: #A0 b: #A1);
        imu: (BNO085 tx: #C6 rx: #C7);
        ranges: self rangeSensors;
        yourself.
    Robot start.!

rangeSensors
    "Answer the sensor in front, and then those at the back on the left, in the middle and on the
    right. They share a bus, so each has an address and a shutdown pin of its own."

    | i2c |
    i2c := I2C scl: #B10 sda: #B11.
    ^{
        VL6180X on: i2c address: 16r30 shutdown: #C0.
        VL53L1X on: i2c address: 16r31 shutdown: #C13.
        VL53L1X on: i2c address: 16r32 shutdown: #C14.
        VL53L1X on: i2c address: 16r33 shutdown: #C15}.! !
