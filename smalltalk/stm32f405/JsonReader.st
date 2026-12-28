"Reads the members of a JSON object. Strings, true, false and null become what they are here,
but escapes in strings stay as they are, and numbers, arrays and other objects are only
checked. What is not JSON is an Error."!

Object subclass: #JsonReader
    instanceVariableNames: 'text at'!

!JsonReader class methodsFor: 'reading'!
membersOf: aString
    "Names and values by turns"
    ^self new setText: aString; readAll! !

!JsonReader methodsFor: 'initialization'!
setText: aString
    text := aString.
    at := 1! !

!JsonReader methodsFor: 'reading'!
readAll
    | members |
    members := self readObject.
    self skipSpace.
    at > text size ifFalse: [^self fail].
    ^members!

readObject
    | members |
    members := #().
    self expect: ${.
    (self skipIf: $}) ifTrue: [^members].
    [| name |
     self skipSpace.
     name := self readString.
     self expect: $:.
     members := members , {name. self readValue}.
     self skipIf: $,] whileTrue.
    self expect: $}.
    ^members!

readArray
    self expect: $[.
    (self skipIf: $]) ifTrue: [^#array].
    [self readValue. self skipIf: $,] whileTrue.
    self expect: $].
    ^#array!

readValue
    | c |
    self skipSpace.
    c := self peek.
    c = $" ifTrue: [^self readString].
    c = ${ ifTrue: [self readObject. ^#object].
    c = $[ ifTrue: [^self readArray].
    c = $t ifTrue: [^self word: 'true' means: true].
    c = $f ifTrue: [^self word: 'false' means: false].
    c = $n ifTrue: [^self word: 'null' means: nil].
    ^self readNumber!

readString
    | start |
    self expect: $".
    start := at.
    [self peek = $"] whileFalse: [at := at + (self peek = $\ ifTrue: [2] ifFalse: [1])].
    at := at + 1.
    ^text copyFrom: start to: at - 2!

readNumber
    | start |
    start := at.
    [at <= text size and: [('+-.eE0123456789' indexOf: (text at: at)) > 0]] whileTrue: [at := at + 1].
    at = start ifTrue: [^self fail].
    ^#number! !

!JsonReader methodsFor: 'private'!
peek
    ^at > text size ifTrue: [self fail] ifFalse: [text at: at]!

skipSpace
    [at <= text size and: [(text at: at) value <= 32]] whileTrue: [at := at + 1]!

skipIf: aCharacter
    self skipSpace.
    self peek = aCharacter ifFalse: [^false].
    at := at + 1.
    ^true!

expect: aCharacter
    (self skipIf: aCharacter) ifFalse: [self fail]!

word: aString means: anObject
    (at + aString size - 1 <= text size and: [(text copyFrom: at to: at + aString size - 1) = aString])
        ifFalse: [^self fail].
    at := at + aString size.
    ^anObject!

fail
    ^Error signal: 'not JSON, at ' , at printString! !
