"For tests: a servo, a pulse input, an encoder, an IMU or a range sensor"!

Object subclass: #FakePart
    instanceVariableNames: 'value age startBlock isStarted'!

!FakePart methodsFor: 'setting'!
value: anObject

    value := anObject.!

age: anInteger

    age := anInteger.!

startBlock: aBlock
    "Set what start does, or nil if all goes well."

    startBlock := aBlock.
    isStarted := false.! !

!FakePart methodsFor: 'as the others'!
start

    startBlock isNil ifFalse: [startBlock value].
    isStarted := true.!

isStarted

    ^isStarted.!

value

    ^value.!

pulse: anInteger

    value := anInteger.!

width

    ^value.!

centidegrees

    ^value.!

age

    ^age.!

distance

    ^value.!

isWorking

    ^age notNil and: [age < 250].! !
