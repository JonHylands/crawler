"Reads the members of a JSON object. Strings, true, false and null become what they are here,
but escapes in strings stay as they are, and numbers, arrays and other objects are only
checked. What is not JSON is an Error.

Instance variables:
    text        The String to read.
    position    Where the next character is."!

Object subclass: #JsonReader
    instanceVariableNames: 'text position'!

!JsonReader class methodsFor: 'reading'!
membersOf: aString
    "Answer the members of the object in aString: names and values by turns. A value that is only
    checked is #number, #array or #object."

    ^(self new initialize: aString; yourself) readAll.! !

!JsonReader methodsFor: 'initialization'!
initialize: aString

    text := aString.
    position := 1.! !

!JsonReader methodsFor: 'reading'!
readAll
    "Answer the members of the object, which has to be all there is."

    | members |
    members := self readObject.
    self skipSpace.
    self isAtEnd ifFalse: [^self fail].
    ^members.!

readObject
    "Answer the names and values of an object by turns."

    | members |
    members := #().
    self expect: ${.
    (self skipIf: $}) ifTrue: [^members].

    [members := members , self readMember.
    self skipIf: $,] whileTrue.
    self expect: $}.
    ^members.!

readMember
    "Answer a name and its value."

    | name |
    self skipSpace.
    name := self readString.
    self expect: $:.
    ^{name. self readValue}.!

readArray
    "Check an array, and answer only that it is one."

    self expect: $[.
    (self skipIf: $]) ifTrue: [^#array].

    [self readValue.
    self skipIf: $,] whileTrue.
    self expect: $].
    ^#array.!

readValue
    "Its first character says what kind of value it is."

    | first |
    self skipSpace.
    first := self peek.
    first = $" ifTrue: [^self readString].
    first = ${ ifTrue: [
        self readObject.
        ^#object].
    first = $[ ifTrue: [^self readArray].
    first = $t ifTrue: [^self word: 'true' means: true].
    first = $f ifTrue: [^self word: 'false' means: false].
    first = $n ifTrue: [^self word: 'null' means: nil].
    ^self readNumber.!

readString
    "Answer what is between the quotes. The character after a backslash cannot end it."

    | start |
    self expect: $".
    start := position.
    [self peek = $"] whileFalse: [
        position := position + (self peek = $\ ifTrue: [2] ifFalse: [1])].
    position := position + 1.
    ^text copyFrom: start to: position - 2.!

readNumber
    "Skip the characters that numbers have, and answer only that it is one."

    | start |
    start := position.
    [self isAtEnd not and: [('+-.eE0123456789' indexOf: self peek) > 0]] whileTrue: [
        position := position + 1].
    position = start ifTrue: [^self fail].
    ^#number.! !

!JsonReader methodsFor: 'private'!
isAtEnd

    ^position > text size.!

peek
    "Answer the next character without going past it."

    ^self isAtEnd ifTrue: [self fail] ifFalse: [text at: position].!

skipSpace

    [self isAtEnd not and: [self peek value <= 32]] whileTrue: [position := position + 1].!

skipIf: aCharacter
    "Go past aCharacter if it is next, not counting space. Answer whether it was."

    self skipSpace.
    self peek = aCharacter ifFalse: [^false].
    position := position + 1.
    ^true.!

expect: aCharacter
    "Go past aCharacter, which has to be next."

    (self skipIf: aCharacter) ifFalse: [self fail].!

word: aString means: anObject
    "Go past aString, which has to be next, and answer anObject."

    | last |
    last := position + aString size - 1.
    (last <= text size and: [(text copyFrom: position to: last) = aString]) ifFalse: [^self fail].
    position := last + 1.
    ^anObject.!

fail

    ^Error signal: 'not JSON, at ' , position printString.! !
