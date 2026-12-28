"The link to the remote control (URC): a serial port to the ESP32, which passes on what the URC
sends by radio, as lines of JSON.

All lines go into a queue, from which the bus master fetches them. On the way, the few that
decide whether the robot may move are read here, so that stopping never depends on the bus
master.

state is that of the mission: #idle if there is none, #paused, or #go."!

Object subclass: #UrcLink
    instanceVariableNames: 'uart forwarderQueue line lineSize lines state lastHeard hasSaidHello process'!

!UrcLink class methodsFor: 'instance creation'!
on: aUART

    ^self new initialize: aUART; yourself.! !

!UrcLink methodsFor: 'initialization'!
initialize: aUART
    "Begin without a mission."

    uart := aUART.
    forwarderQueue := ForwarderQueue capacity: self queueCapacity.
    line := String new: self longestLine.
    lineSize := 0.
    lines := 0.
    state := #idle.
    hasSaidHello := false.! !

!UrcLink methodsFor: 'constants'!
queueCapacity
    "How many bytes can wait for the bus master."

    ^8192.!

longestLine
    "How long a line can be to be read here. Longer ones never decide whether the robot may
    move; they are only passed on."

    ^400.! !

!UrcLink methodsFor: 'running'!
start
    "Begin to listen to the URC."

    self stop.
    process := [[self receive: (ByteArray with: uart next) , uart read] repeat] newProcess.
    process
        name: 'URC';
        priority: Processor userInterruptPriority;
        resume.!

stop

    process isNil ifFalse: [process terminate].
    process := nil.! !

!UrcLink methodsFor: 'accessing'!
forwarderQueue

    ^forwarderQueue.!

lines
    "Answer how many lines have come."

    ^lines.!

state

    ^state.!

state: aSymbol

    state := aSymbol.!

pause
    "Stop the mission until the URC says go again."

    state := #paused.! !

!UrcLink methodsFor: 'testing'!
hasMission
    "Is there a mission, paused or not?"

    ^state ~~ #idle.!

mayGo
    "Is there a mission that is not paused?"

    ^state == #go.!

hasSaidHello

    ^hasSaidHello.!

isAliveWithin: milliseconds
    "Has anything come in that time? A URC that never says hello is not expected to go on
    sending; nor is any if milliseconds is 0."

    ^hasSaidHello not
        or: [milliseconds = 0
        or: [(Smalltalk millisecondsSince: lastHeard) < milliseconds]].! !

!UrcLink methodsFor: 'sending'!
send: aByteArray
    "Send something to the URC."

    uart write: aByteArray.! !

!UrcLink methodsFor: 'receiving'!
receive: bytes
    "Divide what has come into lines. Each ends with a line feed; empty ones are ignored."

    | start end |
    start := 1.
    [(end := bytes indexOf: 10 from: start) > 0] whileTrue: [
        self add: bytes from: start to: end - 1.
        lineSize > 0 ifTrue: [self endLine].
        start := end + 1].
    self add: bytes from: start to: bytes size.!

add: bytes from: start to: stop
    "Add part of a line to the queue, and as much of it as there is room for to the line that is
    read here. lineSize counts all of it, to show if it is too long."

    | count room |
    count := stop - start + 1.
    count < 1 ifTrue: [^self].

    room := count min: line size - lineSize.
    room > 0 ifTrue: [
        line replaceFrom: lineSize + 1 to: lineSize + room with: bytes startingAt: start].
    lineSize := lineSize + count.
    forwarderQueue add: bytes from: start to: stop.!

endLine
    "Read a complete line, even if there is no room for it in the queue."

    lines := lines + 1.
    lastHeard := Smalltalk milliseconds.
    lineSize <= line size ifTrue: [self readLine].
    lineSize := 0.
    forwarderQueue endLine.!

readLine
    "Do what the line says. What is not JSON is ignored."

    [self readMessage: (JsonReader membersOf: (line copyFrom: 1 to: lineSize))]
        on: Error
        do: [:e | nil].!

readMessage: members
    "Follow the mission. members has names and values by turns. A mission goes only if paused is
    really false, and not if it is missing or something else."

    | type paused |
    type := nil.
    paused := true.
    1 to: members size by: 2 do: [:i |
        (members at: i) = 'type' ifTrue: [type := members at: i + 1].
        (members at: i) = 'paused' ifTrue: [paused := members at: i + 1]].

    type = 'HELLO' ifTrue: [hasSaidHello := true].
    type = 'MISSION-STARTED' ifTrue: [state := #paused].
    type = 'MISSION-STATUS' ifTrue: [state := paused == false ifTrue: [#go] ifFalse: [#paused]].
    (type = 'MISSION-ENDED' or: [type = 'SHUTDOWN']) ifTrue: [state := #idle].! !
