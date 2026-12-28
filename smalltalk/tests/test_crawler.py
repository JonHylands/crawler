#!/usr/bin/env python3
"""Test the Smalltalk program of Crawler's STM32F405: make test, in the folder above

The simulator's own firmware tests are run against it too, and it is compared with the
MicroPython firmware on random input."""
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
MST = os.environ.get("MST", os.path.join(HERE, "..", "..", "..", "MicroSmalltalk"))

CYCLE = "Main at: {} steering: {} throttle: {} encoder: 7 imu: #(1 -2 3) age: 5 ranges: #(1 2 3 nil) ages: #(1 1 1 {})"


def cycle(ms, steering="nil", throttle="nil", age="1"):
    return CYCLE.format(ms, steering, throttle, age)


def line(text):
    return "Urc write: ((ByteArray new: {}) replaceFrom: 1 to: {} with: '{}' startingAt: 1; yourself). Urc write: #[10]. Robot urc missionState".format(len(text), len(text), text)


def packet(code, *parameters):
    return f"Master read. Master write: (BioloidPacket id: 140 code: {code} parameters: #[{' '.join(map(str, parameters))}]) asByteArray. (BioloidPacket readFrom: Master) parameters"


GO = '{"type":"MISSION-STATUS","paused":false}'
tests = [
    ("[Robot isNil] whileTrue: [Smalltalk wait: 1]. Smalltalk wait: 5", "a SystemDictionary"),
    # Without a mission the receiver drives, if both its signals are there
    (cycle(100, 1600, 1400), "(1600 1400)"),
    (cycle(120, 800, 2200), "(1000 2000)"),
    (cycle(140, 1600), "(1500 1500)"),
    # A mission
    (line('{"type":"HELLO"}'), "#idle"),
    (line('{"type":"MISSION-STARTED","cat":"x"}'), "#paused"),
    (packet(3, 46, 40, 236) + ". " + cycle(160, 1600, 1400), "(1500 1500)"),
    (line(GO), "#go"),
    (packet(3, 46, 40, 236) + ". " + cycle(180, 1600, 1400), "(1400 1700)"),
    (cycle(400), "(1400 1700)"),
    (cycle(420), "(1500 1500)"),  # the command is 250 ms old
    (packet(2, 46, 2), "#[0 0]"),
    (packet(3, 70, 10) + ". " + packet(3, 46, 156, 100) + ". " + cycle(440), "(2000 1450)"),
    # Lines that end it, or do not
    (line('{"type":"MISSION-STATUS","paused":null}'), "#paused"),
    (line(GO), "#go"),
    (line('{"type":"MISSION-ENDED"'), "#go"),
    (line('{"type":"MISSION-ENDED"} x'), "#go"),
    (line('{"a":{"type":"MISSION-ENDED"}}'), "#go"),
    (line("[" * 390), "#go"),
    (line(GO.replace("}", ',"x":"' + "y" * 400 + '"}').replace("false", "true")), "#go"),  # too long to be one
    (line('{ "x" : [1, -2.5e3, {}, []], "s": "a\\"b", "type" : "MISSION-STATUS" }'), "#paused"),
    (line(GO), "#go"),
    # The remote control falls silent; then it is there again, but has to say go
    ("Now := 6439. " + packet(3, 46, 0, 0) + ". " + cycle(6439) + ". Robot mode", "#autonomous"),
    ("Now := 6440. " + packet(3, 46, 0, 0) + ". " + cycle(6440) + ". Robot mode", "#stopped"),
    (line('{"type":"HELLO"}') + ". " + packet(3, 46, 0, 0) + ". " + cycle(6460) + ". Robot mode", "#stopped"),
    (line(GO) + ". " + packet(3, 46, 0, 0) + ". " + cycle(6480) + ". Robot mode", "#autonomous"),
    # The clock begins again at 0
    (packet(3, 46, 9, 0) + ". " + line('{"type":"HELLO"}') + ". Now := 1073741800. " + line(GO) + ". " + packet(3, 46, 9, 0) + ". " + cycle(30) + ". Robot mode", "#autonomous"),
    # The queue. Even if it is full a pause is a pause
    ("[Robot urc forwarderQueue bytesWaiting > 0] whileTrue: [" + packet(2, 100, 241) + "]. " + line("ab") + ". " + packet(2, 100, 5), "#[3 97 98 10 0]"),
    ("30 timesRepeat: [Urc write: (ByteArray new: 300); write: #[10]]. {Robot urc forwarderQueue bytesWaiting. Robot urc forwarderQueue linesDropped}", "(8127 3)"),
    ("Urc write: ((ByteArray new: 60) at: 60 put: 10; yourself). {Robot urc forwarderQueue bytesWaiting. Robot urc forwarderQueue linesDropped}", "(8187 3)"),
    (line('{"type":"MISSION-STATUS","paused":true}') + ". {Robot urc missionState. Robot urc forwarderQueue linesDropped}", "(#paused 4)"),
    ("Urc read. " + packet(3, 101, 104, 105, 10) + ". Urc read", "#[104 105 10]"),
    # A part that fails must not leave the motor running
    (line(GO) + ". " + packet(3, 46, 50, 0) + ". " + cycle(50), "(1500 1550)"),
    ("(Parts at: 6) value: 3. " + packet(3, 46, 50, 0) + ". Robot cycle. {(Parts at: 1) value. (Parts at: 2) value. Robot errorCount}",
     "Crawler: SmallInteger>>#at:: not indexable\n(1500 1500 1)"),
    (cycle(70), "(1500 1550)"),
    # Three sensors at the back
    (packet(2, 58, 1), "#[95]"),
    (packet(2, 68, 1), "#[0]"),
    (cycle(90, age="nil") + ". " + packet(2, 58, 1), "#[91]"),
    (packet(2, 68, 1), "#[8]"),  # it is the one on the right
    (cycle(110) + ". " + packet(2, 68, 1), "#[0]"),
    # Sensors that fail at the start
    ("(Parts copyFrom: 7 to: 10) doWithIndex: [:each :i | each startBlock: (i = 3 ifTrue: [[DeviceError signal: 'no answer']])]. Robot startRanges. (Parts copyFrom: 7 to: 10) collect: [:each | each isStarted]",
     "Crawler: back center range sensor: no answer\n(true true false true)"),
]

if __name__ == "__main__":
    text = "".join(code + "\nTranscript show: '----'; cr\n" for code, _ in tests)
    run = subprocess.run([os.path.join(MST, "build/mst"), os.path.join(HERE, "..", "build", "crawler_test.img")], input=text, capture_output=True, text=True, timeout=60)
    got = [g.strip("\n") for g in run.stdout.split("----\na TranscriptStream\n")]
    failures = 0
    for (code, want), answer in zip(tests, got):
        if answer != want:
            failures += 1
            print(f"FAIL {code[:300]}\n     expected: {want}\n     got: {answer[:300]}")
    if len(got) != len(tests) + 1:
        failures += 1
        print("FAIL number of answers", len(got), run.stderr[-500:])
    for args in (["rules.py"], ["compare.py", "1", "10", "400"]):
        run = subprocess.run([sys.executable, os.path.join(HERE, args[0]), *args[1:]], capture_output=True, text=True, timeout=100)
        print("crawler:", (run.stdout.strip() or "?").splitlines()[-1][:80])
        if run.returncode:
            failures += 1
            print("FAIL", args[0], run.stdout[-600:], run.stderr[-900:])
    print(f"crawler: {len(tests)} checks, {failures} failures")
    sys.exit(failures != 0)
