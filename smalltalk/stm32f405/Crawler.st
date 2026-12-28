"What the STM32 of the robot Crawler does: 50 times a second it decides who drives, moves the
servos, and puts what the sensors say into the table that the Pi reads.

mode is 2 (RC) if there is no mission: the receiver drives. It is 0 (autonomous) if the
mission may go and the Pi's commands are fresh, and otherwise 1: stopped. If the URC is not
heard any more, the mission is paused until the URC says go again.

The table is that of Crawler's control_table.py."!

Object subclass: #Crawler
    instanceVariableNames: 'device urc imu ranges encoder steeringInput throttleInput steeringServo throttleServo mode commanded sequence errors timers starter'!

!Crawler methodsFor: 'initialization'!
pi: aUART urc: anotherUART
    urc := UrcLink on: anotherUART.
    device := BioloidDevice on: aUART id: 140 size: 80.
    mode := 2.
    sequence := errors := 0.
    timers := #().
    self fillTable; connectMailbox.
    device onWrite: [:address :count | self wrote: address to: address + count - 1]!

imu: aBNO085
    imu := aBNO085!

ranges: anArray
    "In front, and then on the left, in the middle and on the right at the back"
    ranges := anArray!

encoder: anEncoder
    encoder := anEncoder!

steeringInput: aPulseInput throttleInput: another
    steeringInput := aPulseInput.
    throttleInput := another!

steeringServo: aPWM throttleServo: another
    steeringServo := aPWM.
    throttleServo := another.
    self neutral!

fillTable
    device shortAt: 0 put: 17165; at: 2 put: 2; at: 3 put: 140; at: 4 put: 1; at: 16 put: 2; at: 44 put: mode.
    device at: 70 put: 100; at: 71 put: 25; at: 72 put: 6.
    32 to: 38 by: 2 do: [:address | device shortAt: address put: 65535].
    device allowWriting: 25 to: 25; allowWriting: 46 to: 47; allowWriting: 70 to: 73!

connectMailbox
    device beforeRead: [device shortAt: 60 put: urc mailbox size].
    device read: 100 with: [:count | count <= 241 ifTrue: [self mail: count]].
    device write: 101 with: [:bytes | urc send: bytes. true]!

mail: count
    "Always as much as was asked for; the first byte tells how much of it counts."
    | bytes |
    bytes := ByteArray new: count.
    bytes at: 1 put: (urc mailbox moveTo: bytes from: 2).
    ^bytes! !

!Crawler methodsFor: 'running'!
start
    "The sensors take their time to start, and have a lower priority: whatever happens to
    them, the servos and the Pi do not wait."
    self stop.
    device start.
    urc start.
    timers := {
        Timer every: 20 ms do: [self cycle].
        (Timer every: 20 ms do: [ranges do: [:each | each update]]) priority: 55}.
    starter := [[self startRanges. Smalltalk wait: 10 seconds] repeat] newProcess.
    starter name: 'range start'; priority: 45; resume!

stop
    timers do: [:each | each stop].
    timers := #().
    starter isNil ifFalse: [starter terminate].
    starter := nil.
    urc stop.
    device stop.
    self neutral!

startRanges
    "Those that do not work, one after the other"
    ranges do: [:each |
        each isWorking ifFalse: [[each start] on: DeviceError do: [:e | nil]]]! !

!Crawler methodsFor: 'control'!
cycle
    "An error must not leave the motor running."
    [self control] on: Error do: [:e |
        self neutral.
        errors := errors + 1.
        errors < 5 ifTrue: [Transcript show: 'Crawler: ' , e description; cr]]!

control
    | isAlive isFresh speed steering throttleIn steeringIn throttlePulse steeringPulse |
    isAlive := urc isAlive: (device at: 72).
    (isAlive not and: [urc state = 2]) ifTrue: [urc state: 1].
    isFresh := self isCommandFresh.
    mode := self modeIfAlive: isAlive fresh: isFresh.
    speed := device signedAt: 46.
    steering := device signedAt: 47.
    "An old command must not come back to life later."
    mode = 0 ifFalse: [device at: 46 put: 0; at: 47 put: 0].
    throttleIn := throttleInput width.
    steeringIn := steeringInput width.
    throttlePulse := steeringPulse := 1500.
    mode = 0 ifTrue: [
        throttlePulse := self pulseFor: speed limit: (device at: 70).
        steeringPulse := self pulseFor: steering limit: 100].
    (mode = 2 and: [throttleIn notNil and: [steeringIn notNil]]) ifTrue: [
        throttlePulse := throttleIn.
        steeringPulse := steeringIn].
    throttleServo pulse: ((throttlePulse max: 1000) min: 2000).
    steeringServo pulse: ((steeringPulse max: 1000) min: 2000).
    self tellMotion.
    self tellRanges.
    self tellFlagsIfAlive: isAlive fresh: isFresh receiver: (throttleIn notNil and: [steeringIn notNil]).
    self tellState.
    device shortAt: 48 put: (steeringIn isNil ifTrue: [0] ifFalse: [steeringIn]).
    device shortAt: 50 put: (throttleIn isNil ifTrue: [0] ifFalse: [throttleIn]).
    device shortAt: 64 put: steeringPulse; shortAt: 66 put: throttlePulse!

modeIfAlive: isAlive fresh: isFresh
    urc state = 0 ifTrue: [^2].
    ^(urc state = 2 and: [isFresh and: [isAlive]]) ifTrue: [0] ifFalse: [1]!

isCommandFresh
    commanded isNil ifTrue: [^false].
    (Smalltalk millisecondsSince: commanded) < ((device at: 71) * 10) ifTrue: [^true].
    commanded := nil.
    ^false!

pulseFor: percent limit: limit
    | most |
    most := limit min: 100.
    ^1500 + (((percent min: most) max: 0 - most) * 5)!

neutral
    throttleServo isNil ifFalse: [throttleServo pulse: 1500].
    steeringServo isNil ifFalse: [steeringServo pulse: 1500]!

wrote: first to: last
    "The Pi has changed the table."
    (first <= 47 and: [last >= 46]) ifTrue: [commanded := Smalltalk milliseconds].
    "The state of a URC that talks to the Pi and not to the ESP32"
    (first <= 73 and: [last >= 73 and: [(device at: 73) <= 2]]) ifTrue: [urc state: (device at: 73)]! !

!Crawler methodsFor: 'table'!
tellMotion
    | angles |
    angles := imu centidegrees.
    angles isNil ifFalse: [
        device shortAt: 26 put: (angles at: 2); shortAt: 28 put: (angles at: 3); shortAt: 30 put: (angles at: 1)].
    device longAt: 40 put: encoder value.
    device at: 43 put: ((device at: 43) bitAnd: 127) "31 bits"!

tellRanges
    ranges doWithIndex: [:each :i | | mm |
        mm := each distance.
        device shortAt: 30 + (i * 2) put: (mm isNil ifTrue: [65535] ifFalse: [mm])]!

tellFlagsIfAlive: isAlive fresh: isFresh receiver: hasReceiver
    | flags |
    flags := 0.
    (imu age notNil and: [imu age < 100]) ifTrue: [flags := flags + 1].
    ((ranges at: 1) age notNil and: [(ranges at: 1) age < 200]) ifTrue: [flags := flags + 2].
    ((ranges at: 2) isWorking and: [(ranges at: 3) isWorking and: [(ranges at: 4) isWorking]]) ifTrue: [flags := flags + 4].
    isAlive ifTrue: [flags := flags + 8].
    isFresh ifTrue: [flags := flags + 16].
    hasReceiver ifTrue: [flags := flags + 32].
    urc hasSaidHello ifTrue: [flags := flags + 64].
    device at: 58 put: flags!

tellState
    sequence := sequence + 1 bitAnd: 65535.
    device at: 44 put: mode.
    device longAt: 52 put: Smalltalk milliseconds.
    device shortAt: 56 put: sequence; at: 59 put: urc state.
    device at: 62 put: (self byteFor: imu age); at: 63 put: (self byteFor: (ranges at: 1) age)!

byteFor: age
    ^age isNil ifTrue: [255] ifFalse: [age min: 255]! !

!Crawler methodsFor: 'accessing'!
device
    ^device!

urc
    ^urc!

ranges
    ^ranges!

mode
    ^mode!

errors
    ^errors!

show
    "Twice a second, until Ctrl-C"
    [Transcript show: (#('AUTONOMOUS' 'STOPPED' 'RC') at: mode + 1);
        show: ' urc '; show: urc state printString;
        show: ' yaw pitch roll '; show: imu centidegrees printString;
        show: ' mm '; show: (ranges collect: [:each | each distance]) printString;
        show: ' encoder '; show: encoder value printString;
        show: ' lines '; show: urc lines printString;
        show: ' packets '; show: device packets printString;
        show: ' errors '; show: errors printString; cr.
     Smalltalk wait: 500 ms] repeat! !
