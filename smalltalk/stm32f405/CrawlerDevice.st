"Crawler's STM32F405 as a device on the Bioloid bus. It adds what is particular to Crawler's
control table: this is the only class that knows the addresses, and how each value is stored.
All others use real units, and nil for no reading.

The addresses are those of Crawler's control_table.py. They all have a getter or a setter
here, or both, depending on what the robot needs."!

BioloidDevice subclass: #CrawlerDevice
    instanceVariableNames: ''!

!CrawlerDevice class methodsFor: 'instance creation'!
on: aUART
    "Answer a device on that serial port, with the initial values in its table. Say start
    when the rest is ready."

    ^(self on: aUART id: self deviceId size: self tableSize)
        initializeTable;
        yourself.! !

!CrawlerDevice class methodsFor: 'constants'!
deviceId
    "The robot's address on the bus."

    ^140.!

tableSize
    "How many bytes the control table has."

    ^80.! !

!CrawlerDevice methodsFor: 'initialization'!
initializeTable
    "Fill in the initial values of the control table."

    self
        initializeIdentity;
        initializeSettings;
        clearRanges;
        allowWriting.!

initializeIdentity
    "Fill in what every Bioloid device has in its table. The id is there already."

    self
        modelNumber: 17165;
        firmwareVersion: 2;
        baudRateCode: 1;
        statusReturnLevel: 2.!

initializeSettings
    "Fill in the settings that the bus master may change."

    self
        speedLimit: 100;
        commandTimeout: 250 ms;
        linkTimeout: 6 seconds.!

clearRanges
    "Say that no range sensor has a reading yet."

    self
        frontRange: nil;
        backLeftRange: nil;
        backCenterRange: nil;
        backRightRange: nil.!

allowWriting
    "Let the bus master write the LED, its command, and the settings with the URC event."

    self
        allowWriting: 25 to: 25;
        allowWriting: 46 to: 47;
        allowWriting: 70 to: 73.! !

!CrawlerDevice methodsFor: 'command'!
speedCommand
    "Answer the speed that the bus master wants, from -100 to 100 percent."

    ^self signedAt: 46.!

steeringCommand
    "Answer the steering that the bus master wants, from -100 to 100 percent. Right is positive."

    ^self signedAt: 47.!

clearCommand
    "Forget the bus master's speed and steering."

    self
        at: 46 put: 0;
        at: 47 put: 0.! !

!CrawlerDevice methodsFor: 'settings'!
speedLimit
    "Answer how much of full speed the bus master may use, in percent."

    ^self at: 70.!

speedLimit: percent

    self at: 70 put: percent.!

commandTimeout
    "Answer after how many milliseconds the bus master's command is too old."

    ^(self at: 71) * 10.!

commandTimeout: milliseconds
    "It is stored in units of 10 ms."

    self at: 71 put: milliseconds // 10.!

linkTimeout
    "Answer after how many milliseconds without a word from the URC the robot stops, or 0
    if it never does."

    ^(self at: 72) * 1000.!

linkTimeout: milliseconds
    "It is stored in seconds."

    self at: 72 put: milliseconds // 1000.! !

!CrawlerDevice methodsFor: 'motion'!
yaw: yaw pitch: pitch roll: roll
    "Set the angles, in hundredths of a degree."

    self
        shortAt: 26 put: pitch;
        shortAt: 28 put: roll;
        shortAt: 30 put: yaw.!

encoder: anInteger
    "Set the encoder's count. The bus master expects 31 bits, so the highest one is cleared."

    self longAt: 40 put: anInteger.
    self at: 43 put: ((self at: 43) bitAnd: 127).!

imuAge: milliseconds
    "Set the age of the angles, or nil if there are none."

    self ageAt: 62 put: milliseconds.! !

!CrawlerDevice methodsFor: 'ranges'!
frontRange: millimeters

    self rangeAt: 32 put: millimeters.!

backLeftRange: millimeters

    self rangeAt: 34 put: millimeters.!

backCenterRange: millimeters

    self rangeAt: 36 put: millimeters.!

backRightRange: millimeters

    self rangeAt: 38 put: millimeters.!

frontRangeAge: milliseconds
    "Set the age of the front range, or nil if there is none."

    self ageAt: 63 put: milliseconds.! !

!CrawlerDevice methodsFor: 'failed ranges'!
hasFrontRangeFailed: aBoolean

    self bit: 1 at: 68 put: aBoolean.!

hasBackLeftRangeFailed: aBoolean

    self bit: 2 at: 68 put: aBoolean.!

hasBackCenterRangeFailed: aBoolean

    self bit: 4 at: 68 put: aBoolean.!

hasBackRightRangeFailed: aBoolean

    self bit: 8 at: 68 put: aBoolean.! !

!CrawlerDevice methodsFor: 'driving'!
mode: aSymbol
    "Set who drives: #autonomous is the bus master, #stopped is nobody, and #remoteControl is
    the receiver."

    self at: 44 put: (#(#autonomous #stopped #remoteControl) indexOf: aSymbol) - 1.!

steeringSignal: microseconds
    "Set the receiver's pulse for the steering, or nil if there is none."

    self signalAt: 48 put: microseconds.!

throttleSignal: microseconds
    "Set the receiver's pulse for the throttle, or nil if there is none."

    self signalAt: 50 put: microseconds.!

steeringPulse: microseconds
    "Set the pulse for the steering servo."

    self shortAt: 64 put: microseconds.!

throttlePulse: microseconds
    "Set the pulse for the motor controller."

    self shortAt: 66 put: microseconds.! !

!CrawlerDevice methodsFor: 'state'!
time: milliseconds
    "Set when the rest of the table was filled in."

    self longAt: 52 put: milliseconds.!

sequence: anInteger
    "Set the number of this round of the control loop, from 0 to 65535."

    self shortAt: 56 put: anInteger.!

missionState: aSymbol
    "Set the state of the mission: #idle, #paused or #go. See UrcLink."

    self at: 59 put: (self missionStates indexOf: aSymbol) - 1.!

urcBytesWaiting: count
    "Set how many bytes from the URC wait for the bus master."

    self shortAt: 60 put: count.! !

!CrawlerDevice methodsFor: 'flags'!
isImuFresh: aBoolean

    self flag: 1 put: aBoolean.!

isFrontRangeFresh: aBoolean

    self flag: 2 put: aBoolean.!

areBackRangesWorking: aBoolean

    self flag: 4 put: aBoolean.!

isUrcAlive: aBoolean

    self flag: 8 put: aBoolean.!

isCommandFresh: aBoolean

    self flag: 16 put: aBoolean.!

hasReceiverSignal: aBoolean

    self flag: 32 put: aBoolean.!

hasUrcSaidHello: aBoolean

    self flag: 64 put: aBoolean.! !

!CrawlerDevice methodsFor: 'events'!
onCommand: aBlock onMissionState: anotherBlock
    "Evaluate aBlock when the bus master has written its speed or steering. Evaluate
    anotherBlock with the new state of the mission when the bus master has written that; states
    that do not exist are ignored."

    self onWrite: [:address :count | | last |
        last := address + count - 1.
        (address <= 47 and: [last >= 46]) ifTrue: [aBlock value].
        (address <= 73 and: [last >= 73 and: [(self at: 73) <= 2]]) ifTrue: [
            anotherBlock value: (self missionStates at: (self at: 73) + 1)]].!

onReadFromUrc: aBlock
    "Evaluate aBlock with a number of bytes when the bus master fetches what the URC has sent.
    aBlock answers that many bytes. 241 are the most that can be fetched at once."

    self read: 100 with: [:count |
        count <= 241 ifTrue: [aBlock value: count]].!

onWriteToUrc: aBlock
    "Evaluate aBlock with the bytes that the bus master sends to the URC."

    self write: 101 with: [:bytes |
        aBlock value: bytes.
        true].! !

!CrawlerDevice methodsFor: 'private'!
missionStates
    "Answer the states of a mission, in the order of their numbers in the table, from 0."

    ^#(#idle #paused #go).!

rangeAt: address put: millimeters
    "Store a distance. No reading is 65535."

    self shortAt: address put: (millimeters isNil ifTrue: [65535] ifFalse: [millimeters]).!

signalAt: address put: microseconds
    "Store a pulse of the receiver. No signal is 0."

    self shortAt: address put: (microseconds isNil ifTrue: [0] ifFalse: [microseconds]).!

ageAt: address put: milliseconds
    "Store an age in one byte. 255 is that old or older, or no reading."

    self at: address put: (milliseconds isNil ifTrue: [255] ifFalse: [milliseconds min: 255]).!

flag: bit put: aBoolean

    self bit: bit at: 58 put: aBoolean.!

bit: bit at: address put: aBoolean
    "Set or clear one bit of a byte, and leave the others alone."

    | others |
    others := (self at: address) bitAnd: 255 - bit.
    self at: address put: (aBoolean ifTrue: [others + bit] ifFalse: [others]).! !
