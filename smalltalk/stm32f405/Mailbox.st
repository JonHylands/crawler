"Lines that wait until somebody fetches them, as bytes, in one block of memory. A line for
which there is no room is left out as a whole."!

Object subclass: #Mailbox
    instanceVariableNames: 'bytes head count unfinished isTooLong dropped'!

!Mailbox class methodsFor: 'instance creation'!
new: size
    ^self new setSize: size! !

!Mailbox methodsFor: 'initialization'!
setSize: size
    bytes := ByteArray new: size.
    head := count := unfinished := dropped := 0.
    isTooLong := false! !

!Mailbox methodsFor: 'accessing'!
size
    "The bytes of complete lines"
    ^count!

dropped
    "How many lines"
    ^dropped! !

!Mailbox methodsFor: 'filling'!
add: aByteArray from: start to: stop
    "Part of a line. It cannot be fetched before endLine."
    | n at first |
    n := stop - start + 1.
    (isTooLong or: [count + unfinished + n >= bytes size]) ifTrue: [isTooLong := true. ^self].
    at := head + count + unfinished \\ bytes size.
    first := n min: bytes size - at.
    bytes replaceFrom: at + 1 to: at + first with: aByteArray startingAt: start.
    bytes replaceFrom: 1 to: n - first with: aByteArray startingAt: start + first.
    unfinished := unfinished + n!

endLine
    isTooLong
        ifTrue: [dropped := dropped + 1]
        ifFalse: [
            bytes at: head + count + unfinished \\ bytes size + 1 put: 10.
            count := count + unfinished + 1].
    unfinished := 0.
    isTooLong := false! !

!Mailbox methodsFor: 'fetching'!
moveTo: aByteArray from: start
    "As much as there is, and as fits from start on. Answer how many bytes."
    | n first |
    n := count min: aByteArray size - start + 1.
    first := n min: bytes size - head.
    aByteArray replaceFrom: start to: start + first - 1 with: bytes startingAt: head + 1.
    aByteArray replaceFrom: start + first to: start + n - 1 with: bytes startingAt: 1.
    head := head + n \\ bytes size.
    count := count - n.
    ^n! !
