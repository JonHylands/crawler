"For tests: a servo, a pulse input, an encoder, an IMU or a range sensor"!

Object subclass: #FakePart
    instanceVariableNames: 'value age'!

!FakePart methodsFor: 'setting'!
value: anObject

    value := anObject.!

age: anInteger

    age := anInteger.! !

!FakePart methodsFor: 'as the others'!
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
