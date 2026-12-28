"What the URC has sent, waiting for the bus master to fetch it. A device on the bus cannot speak
first, so UrcLink puts the lines here, and the bus master asks for them when it wants to.

It holds lines of bytes in one block of memory, which is used round and round. A line for which
there is no room is left out as a whole.

Instance variables:
    bytes              A ByteArray, that block of memory.
    readPosition       Where the next byte to fetch is, from 0 on.
    bytesWaiting       How many bytes can be fetched. They begin at readPosition.
    bytesUnfinished    How many bytes come after those, of a line that is not complete.
    isLineTooLong      Whether there was no room for part of that line, so it will be left out.
    linesDropped       How many lines were left out."!

Object subclass: #ForwarderQueue
    instanceVariableNames: 'bytes readPosition bytesWaiting bytesUnfinished isLineTooLong linesDropped'!

!ForwarderQueue class methodsFor: 'instance creation'!
capacity: size
    "Answer an empty queue with room for that many bytes."

    ^self new initialize: size; yourself.! !

!ForwarderQueue methodsFor: 'initialization'!
initialize: size

    bytes := ByteArray new: size.
    readPosition := 0.
    bytesWaiting := 0.
    bytesUnfinished := 0.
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
    (isLineTooLong or: [bytesWaiting + bytesUnfinished + count >= bytes size]) ifTrue: [
        isLineTooLong := true.
        ^self].

    "What does not fit before the end of the memory goes on at its beginning."
    position := readPosition + bytesWaiting + bytesUnfinished \\ bytes size.
    untilEnd := count min: bytes size - position.
    bytes replaceFrom: position + 1 to: position + untilEnd with: aByteArray startingAt: start.
    bytes replaceFrom: 1 to: count - untilEnd with: aByteArray startingAt: start + untilEnd.
    bytesUnfinished := bytesUnfinished + count.!

endLine
    "Let the line be fetched, with a line feed at its end, or leave it out if it was too long."

    isLineTooLong
        ifTrue: [linesDropped := linesDropped + 1]
        ifFalse: [
            bytes at: readPosition + bytesWaiting + bytesUnfinished \\ bytes size + 1 put: 10.
            bytesWaiting := bytesWaiting + bytesUnfinished + 1].
    bytesUnfinished := 0.
    isLineTooLong := false.! !

!ForwarderQueue methodsFor: 'fetching'!
fetchInto: aByteArray from: start
    "Move as many bytes as there are, and as fit, into aByteArray, from start on. Answer how
    many."

    | count untilEnd |
    count := bytesWaiting min: aByteArray size - start + 1.
    untilEnd := count min: bytes size - readPosition.
    aByteArray replaceFrom: start to: start + untilEnd - 1 with: bytes startingAt: readPosition + 1.
    aByteArray replaceFrom: start + untilEnd to: start + count - 1 with: bytes startingAt: 1.

    readPosition := readPosition + count \\ bytes size.
    bytesWaiting := bytesWaiting - count.
    ^count.! !
