"What the URC has sent, waiting for the bus master to fetch it. A device on the bus cannot speak
first, so UrcLink puts the lines here, and the bus master asks for them when it wants to.

It holds lines of bytes in one block of memory, which is used round and round. A line for which
there is no room is left out as a whole."!

Object subclass: #ForwarderQueue
    instanceVariableNames: 'bytes head bytesWaiting unfinished isLineTooLong linesDropped'!

!ForwarderQueue class methodsFor: 'instance creation'!
capacity: size
    "Answer an empty queue with room for that many bytes."

    ^self new initialize: size; yourself.! !

!ForwarderQueue methodsFor: 'initialization'!
initialize: size

    bytes := ByteArray new: size.
    head := 0.
    bytesWaiting := 0.
    unfinished := 0.
    isLineTooLong := false.
    linesDropped := 0.! !

!ForwarderQueue methodsFor: 'accessing'!
bytesWaiting
    "Answer how many bytes can be fetched. Only complete lines count."

    ^bytesWaiting.!

linesDropped
    "Answer how many lines were left out because there was no room."

    ^linesDropped.! !

!ForwarderQueue methodsFor: 'adding'!
add: aByteArray from: start to: stop
    "Add part of a line. It cannot be fetched before endLine."

    | count position untilEnd |
    count := stop - start + 1.
    (isLineTooLong or: [bytesWaiting + unfinished + count >= bytes size]) ifTrue: [
        isLineTooLong := true.
        ^self].

    "What does not fit before the end of the memory goes on at its beginning."
    position := head + bytesWaiting + unfinished \\ bytes size.
    untilEnd := count min: bytes size - position.
    bytes replaceFrom: position + 1 to: position + untilEnd with: aByteArray startingAt: start.
    bytes replaceFrom: 1 to: count - untilEnd with: aByteArray startingAt: start + untilEnd.
    unfinished := unfinished + count.!

endLine
    "Let the line be fetched, with a line feed at its end, or leave it out if it was too long."

    isLineTooLong
        ifTrue: [linesDropped := linesDropped + 1]
        ifFalse: [
            bytes at: head + bytesWaiting + unfinished \\ bytes size + 1 put: 10.
            bytesWaiting := bytesWaiting + unfinished + 1].
    unfinished := 0.
    isLineTooLong := false.! !

!ForwarderQueue methodsFor: 'fetching'!
fetchInto: aByteArray from: start
    "Move as many bytes as there are, and as fit, into aByteArray, from start on. Answer how
    many."

    | count untilEnd |
    count := bytesWaiting min: aByteArray size - start + 1.
    untilEnd := count min: bytes size - head.
    aByteArray replaceFrom: start to: start + untilEnd - 1 with: bytes startingAt: head + 1.
    aByteArray replaceFrom: start + untilEnd to: start + count - 1 with: bytes startingAt: 1.

    head := head + count \\ bytes size.
    bytesWaiting := bytesWaiting - count.
    ^count.! !
