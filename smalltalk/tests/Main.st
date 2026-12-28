Object subclass: #Main
    instanceVariableNames: ''!

"Milliseconds, instead of the real ones"!
Smalltalk at: #Now put: nil!
Smalltalk at: #Master put: nil!
Smalltalk at: #Urc put: nil!
Smalltalk at: #Parts put: nil!
Smalltalk at: #Robot put: nil!

!Main class methodsFor: 'startup'!
start
    "Master and Urc are the far ends of the two serial ports. Parts: the servos for steering and
    throttle, the receiver's inputs for both, encoder, IMU, four range sensors."

    | near nearUrc |
    Now := 0.
    near := Line new.
    nearUrc := Line new.
    near other: (Master := Line new).
    Master other: near.
    nearUrc other: (Urc := Line new).
    Urc other: nearUrc.
    Parts := (Array new: 10) collect: [:each | FakePart new].
    (Parts at: 5) value: 0.
    Robot := Crawler new
        initialize;
        master: near urc: nearUrc;
        steeringServo: (Parts at: 1) throttleServo: (Parts at: 2);
        steeringInput: (Parts at: 3) throttleInput: (Parts at: 4);
        encoder: (Parts at: 5);
        imu: (Parts at: 6);
        ranges: (Parts copyFrom: 7 to: 10);
        yourself.
    Robot device start.
    Robot urc start.!

at: milliseconds steering: a throttle: b encoder: c imu: anArray age: d ranges: values ages: ages
    "Set everything, and do one round of the control loop."

    Now := milliseconds.
    (Parts at: 3) value: a.
    (Parts at: 4) value: b.
    (Parts at: 5) value: c.
    (Parts at: 6) value: anArray; age: d.
    1 to: 4 do: [:i | (Parts at: i + 6) value: (values at: i); age: (ages at: i)].
    Robot cycle.
    ^{(Parts at: 1) value. (Parts at: 2) value}.! !

!SystemDictionary methodsFor: 'time'!
milliseconds

    ^Now.! !
