"What the STM32F405 of the robot Crawler does: 50 times a second it decides who drives, moves
the servos, and puts what the sensors say into the control table that the bus master reads.

mode says who drives:
    #remoteControl    There is no mission: the receiver drives.
    #autonomous       The mission may go, and the bus master's command is fresh: it drives.
    #stopped          Nobody does.

If the URC is not heard any more, the mission is paused until the URC says go again.

The parts of the robot:
    device            The CrawlerDevice, with the control table that the bus master reads.
    urc               The UrcLink to the remote control. It knows the state of the mission.
    imu               The BNO085, for the angles.
    ranges            An Array with four RangeSensors: front, back left, back center, back right.
    encoder           The Encoder on the motor.
    steeringInput     A PulseInput for the receiver's steering signal.
    throttleInput     The same for its throttle signal.
    steeringServo     The PWM output to the steering servo.
    throttleServo     The PWM output to the motor controller.

What it knows at the moment:
    mode              Who drives, as above.
    steeringSignal    The receiver's pulse for the steering in microseconds, or nil if there is none.
    throttleSignal    The same for the throttle.
    isUrcAlive        Whether the URC has been heard lately.
    commandTime       When the bus master last wrote a command, in milliseconds of the clock, or nil
                      if there is none or it is too old.
    sequence          The number of this round of the control loop, from 0 to 65535. It tells the bus
                      master that the table is new.
    errorCount        How many rounds of the control loop have failed.

    timers            An Array with two Timers, one for the control loop and one to read the ranges.
                      It is empty while the robot is stopped."!

Object subclass: #Crawler
    instanceVariableNames: 'device urc imu ranges encoder steeringInput throttleInput steeringServo throttleServo mode steeringSignal throttleSignal isUrcAlive commandTime sequence errorCount timers'!

!Crawler methodsFor: 'initialization'!
initialize
    "Begin without a mission."

    mode := #remoteControl.
    isUrcAlive := false.
    sequence := 0.
    errorCount := 0.
    timers := #().!

master: aUART urc: anotherUART
    "Set the serial ports to the bus master and to the URC, and connect the two."

    urc := UrcLink on: anotherUART.
    device := CrawlerDevice on: aUART.
    device mode: mode.
    self connectDevice.!

imu: aBNO085

    imu := aBNO085.!

ranges: anArray
    "Set the range sensors: the one in front, and then those at the back on the left, in the
    middle and on the right."

    ranges := anArray.!

encoder: anEncoder

    encoder := anEncoder.!

steeringInput: aPulseInput throttleInput: anotherPulseInput
    "Set the inputs for the two signals of the receiver."

    steeringInput := aPulseInput.
    throttleInput := anotherPulseInput.!

steeringServo: aPWM throttleServo: anotherPWM
    "Set the outputs to the steering servo and the motor controller, and make both neutral."

    steeringServo := aPWM.
    throttleServo := anotherPWM.
    self neutral.!

connectDevice
    "Say what happens when the bus master reads or writes the table."

    device
        beforeRead: [device urcBytesWaiting: urc forwarderQueue bytesWaiting];
        onCommand: [commandTime := Smalltalk milliseconds] onMissionState: [:state | urc missionState: state];
        onReadFromUrc: [:count | self fetchFromUrc: count];
        onWriteToUrc: [:bytes | urc send: bytes].! !

!Crawler methodsFor: 'constants'!
cycleTime
    "How often everything is done, in milliseconds."

    ^20.!

neutralPulse
    "The pulse for a stopped motor and for wheels that are straight, in microseconds."

    ^1500.!

rangePriority
    "Reading the range sensors comes after the servos and the bus, which have 60."

    ^55.! !

!Crawler methodsFor: 'running'!
start
    "Start everything. The range sensors come last, because each may take up to a second. The servos
    and the bus run already by then, and never wait for them."

    self stop.
    device start.
    urc start.

    timers := {
        Timer every: self cycleTime do: [self cycle].
        (Timer every: self cycleTime do: [self updateRanges]) priority: self rangePriority}.

    self startRanges.!

stop
    "Stop everything, and leave the servos neutral."

    timers do: [:each | each stop].
    timers := #().

    urc stop.
    device stop.
    self neutral.!

startRanges
    "Start the range sensors, one after the other, because they all begin with the same address. One
    that fails is left out; the bus master hears of that from reportFailedRanges."

    ranges doWithIndex: [:each :i |
        [each start] on: DeviceError do: [:e |
            Transcript
                show: 'Crawler: ' , (self rangeNames at: i) , ' range sensor: ' , e description;
                cr]].!

updateRanges

    ranges do: [:each | each update].! !

!Crawler methodsFor: 'control'!
cycle
    "Do one round of the control loop. An error must not leave the motor running. Only the first few
    are shown, because there can be 50 a second."

    [self control] on: Error do: [:e |
        self neutral.
        errorCount := errorCount + 1.
        errorCount < 5 ifTrue: [Transcript show: 'Crawler: ' , e description; cr]].!

control
    "Decide who drives, move the servos, and put everything into the table."

    self
        checkUrc;
        checkCommand;
        chooseMode;
        readReceiver;
        moveServos.

    self
        reportMotion;
        reportRanges;
        reportFailedRanges;
        reportFlags;
        reportState.!

checkUrc
    "If the URC is not heard any more, pause the mission until the URC says go again."

    isUrcAlive := urc isAliveWithin: device linkTimeout.
    (isUrcAlive not and: [urc mayGo]) ifTrue: [urc pause].!

checkCommand
    "Forget the time of the bus master's command if it is too old."

    self isCommandFresh ifFalse: [^self].
    (Smalltalk millisecondsSince: commandTime) < device commandTimeout ifFalse: [commandTime := nil].!

chooseMode
    "Decide who drives. An old command must not come back to life later, so it is cleared
    whenever the bus master does not drive."

    mode := #stopped.
    urc hasMission ifFalse: [mode := #remoteControl].
    (urc mayGo and: [self isCommandFresh]) ifTrue: [mode := #autonomous].

    self isAutonomous ifFalse: [device clearCommand].!

readReceiver
    "Read both signals of the receiver. They are nil if there are none."

    steeringSignal := steeringInput width.
    throttleSignal := throttleInput width.!

moveServos
    "Let whoever drives move the servos. They are neutral if nobody does, or if the receiver
    should and has no signal."

    | steering throttle |
    steering := self neutralPulse.
    throttle := self neutralPulse.

    self isAutonomous ifTrue: [
        steering := self pulseFor: device steeringCommand limit: 100.
        throttle := self pulseFor: device speedCommand limit: device speedLimit].

    (self isRemoteControlled and: [self hasReceiverSignal]) ifTrue: [
        steering := steeringSignal.
        throttle := throttleSignal].

    steeringServo pulse: (self safePulse: steering).
    throttleServo pulse: (self safePulse: throttle).
    device
        steeringPulse: steering;
        throttlePulse: throttle.!

neutral
    "Stop the motor and put the wheels straight, as far as the servos are there yet."

    throttleServo isNil ifFalse: [throttleServo pulse: self neutralPulse].
    steeringServo isNil ifFalse: [steeringServo pulse: self neutralPulse].!

pulseFor: percent limit: limit
    "Answer the pulse for -100 to 100 percent, but for no more than limit either way. Each percent
    is 5 microseconds away from neutral."

    | most |
    most := limit min: 100.
    ^self neutralPulse + (((percent min: most) max: most negated) * 5).!

safePulse: microseconds
    "Answer the nearest pulse that a servo can take."

    ^(microseconds max: 1000) min: 2000.! !

!Crawler methodsFor: 'testing'!
isAutonomous
    "Does the bus master drive?"

    ^mode == #autonomous.!

isRemoteControlled
    "Does the receiver drive?"

    ^mode == #remoteControl.!

isCommandFresh
    "Is there a command from the bus master that is not too old? See checkCommand."

    ^commandTime notNil.!

hasReceiverSignal

    ^steeringSignal notNil and: [throttleSignal notNil].!

isImuFresh
    "Answer whether the angles are from the last 100 ms."

    ^imu age notNil and: [imu age < 100].!

isFrontRangeFresh
    "Answer whether the front sensor has measured in the last 200 ms."

    | age |
    age := self frontRange age.
    ^age notNil and: [age < 200].!

areBackRangesWorking

    ^self backLeftRange isWorking
        and: [self backCenterRange isWorking
        and: [self backRightRange isWorking]].! !

!Crawler methodsFor: 'reporting'!
reportMotion
    "Put the angles, if there are any, and the encoder into the table."

    | angles |
    angles := imu centidegrees.
    angles isNil ifFalse: [
        device yaw: (angles at: 1) pitch: (angles at: 2) roll: (angles at: 3)].
    device
        imuAge: imu age;
        encoder: encoder value.!

reportRanges

    device
        frontRange: self frontRange distance;
        backLeftRange: self backLeftRange distance;
        backCenterRange: self backCenterRange distance;
        backRightRange: self backRightRange distance;
        frontRangeAge: self frontRange age.!

reportFailedRanges
    "Tell the bus master which range sensors do not work, whether they failed at the start or
    stopped later. A distance does not tell: a sensor that works and sees nothing has none
    either."

    device
        hasFrontRangeFailed: self frontRange isWorking not;
        hasBackLeftRangeFailed: self backLeftRange isWorking not;
        hasBackCenterRangeFailed: self backCenterRange isWorking not;
        hasBackRightRangeFailed: self backRightRange isWorking not.!

reportFlags
    "Tell the bus master what works at the moment."

    device
        isImuFresh: self isImuFresh;
        isFrontRangeFresh: self isFrontRangeFresh;
        areBackRangesWorking: self areBackRangesWorking;
        isUrcAlive: isUrcAlive;
        isCommandFresh: self isCommandFresh;
        hasReceiverSignal: self hasReceiverSignal;
        hasUrcSaidHello: urc hasSaidHello.!

reportState
    "Put who drives into the table, with the time and a new sequence number."

    sequence := sequence + 1 bitAnd: 65535.
    device
        mode: mode;
        steeringSignal: steeringSignal;
        throttleSignal: throttleSignal;
        missionState: urc missionState;
        time: Smalltalk milliseconds;
        sequence: sequence.! !

!Crawler methodsFor: 'forwarding'!
fetchFromUrc: count
    "Answer count bytes for the bus master. The first one says how many of the others are from
    the URC."

    | bytes |
    bytes := ByteArray new: count.
    bytes at: 1 put: (urc forwarderQueue fetchInto: bytes from: 2).
    ^bytes.! !

!Crawler methodsFor: 'accessing'!
device

    ^device.!

urc

    ^urc.!

ranges

    ^ranges.!

rangeNames
    "Answer what to call the range sensors, in the order of ranges."

    ^#('front' 'back left' 'back center' 'back right').!

frontRange

    ^ranges at: 1.!

backLeftRange

    ^ranges at: 2.!

backCenterRange

    ^ranges at: 3.!

backRightRange

    ^ranges at: 4.!

mode

    ^mode.!

errorCount
    "Answer how many rounds of the control loop have failed."

    ^errorCount.! !

!Crawler methodsFor: 'printing'!
show
    "Show what goes on in the Transcript, twice a second, until Ctrl-C or Stop."

    [self showOnce.
    Smalltalk wait: 500 ms] repeat.!

showOnce
    "Show one line in the Transcript."

    Transcript
        show: mode;
        show: ' mission '; show: urc missionState;
        show: ' yaw pitch roll '; show: imu centidegrees printString;
        show: ' mm '; show: (ranges collect: [:each | each distance]) printString;
        show: ' encoder '; show: encoder value printString;
        show: ' lines '; show: urc lineCount printString;
        show: ' packets '; show: device packetCount printString;
        show: ' errors '; show: errorCount printString;
        cr.! !
