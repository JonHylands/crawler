"The serial port to the ESP32, which passes on what the remote control (URC) sends: lines of
JSON. They all go into the mailbox, for the Pi to fetch. On the way the few that decide
whether the robot may move are read here, so that stopping never depends on the Pi.

state is 0 if there is no mission, 1 if it is paused, and 2 if it may go."!

Object subclass: #UrcLink
    instanceVariableNames: 'uart mailbox line lineSize state heard hasSaidHello lines process'!

!UrcLink class methodsFor: 'instance creation'!
on: aUART
    ^self new setUART: aUART! !

!UrcLink methodsFor: 'initialization'!
setUART: aUART
    uart := aUART.
    mailbox := Mailbox new: 8192.
    line := String new: 400. "longer ones are none of those read here"
    lineSize := state := lines := 0.
    hasSaidHello := false! !

!UrcLink methodsFor: 'running'!
start
    self stop.
    process := [[self receive: (ByteArray with: uart next) , uart read] repeat] newProcess.
    process name: 'URC'; priority: Processor userInterruptPriority; resume!

stop
    process isNil ifFalse: [process terminate].
    process := nil! !

!UrcLink methodsFor: 'accessing'!
mailbox
    ^mailbox!

state
    ^state!

state: anInteger
    state := anInteger!

lines
    "How many have come"
    ^lines!

hasSaidHello
    ^hasSaidHello!

isAlive: seconds
    "Has anything come in that time? A URC that never says hello is not expected to go on
    sending; nor is any if seconds is 0."
    ^hasSaidHello not or: [seconds = 0 or: [(Smalltalk millisecondsSince: heard) < (seconds * 1000)]]! !

!UrcLink methodsFor: 'sending'!
send: bytes
    uart write: bytes! !

!UrcLink methodsFor: 'receiving'!
receive: bytes
    | start end |
    start := 1.
    [(end := bytes indexOf: 10 from: start) > 0] whileTrue: [
        self add: bytes from: start to: end - 1.
        lineSize > 0 ifTrue: [self endLine].
        start := end + 1].
    self add: bytes from: start to: bytes size!

add: bytes from: start to: stop
    | n |
    stop < start ifTrue: [^self].
    n := stop - start + 1 min: line size - lineSize.
    n > 0 ifTrue: [line replaceFrom: lineSize + 1 to: lineSize + n with: bytes startingAt: start].
    lineSize := lineSize + (stop - start + 1).
    mailbox add: bytes from: start to: stop!

endLine
    "Even if there is no room in the mailbox, it is read here."
    lines := lines + 1.
    heard := Smalltalk milliseconds.
    lineSize <= line size ifTrue: [
        [self read: (JsonReader membersOf: (line copyFrom: 1 to: lineSize))] on: Error do: [:e | nil]].
    lineSize := 0.
    mailbox endLine!

read: members
    "Only false itself ends a pause."
    | type paused |
    type := nil.
    paused := true.
    1 to: members size by: 2 do: [:i |
        (members at: i) = 'type' ifTrue: [type := members at: i + 1].
        (members at: i) = 'paused' ifTrue: [paused := members at: i + 1]].
    type = 'HELLO' ifTrue: [hasSaidHello := true].
    type = 'MISSION-STARTED' ifTrue: [state := 1].
    type = 'MISSION-STATUS' ifTrue: [state := paused == false ifTrue: [2] ifFalse: [1]].
    (type = 'MISSION-ENDED' or: [type = 'SHUTDOWN']) ifTrue: [state := 0]! !
