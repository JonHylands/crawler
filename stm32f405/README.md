# Crawler's STM32F405 (MicroPython)

The board drives the steering servo and ESC, reads the RC receiver, the encoder, the BNO085
(RVC mode) and the time-of-flight sensors. It is Bioloid device 140 to the Pi (UART1, 1 Mbaud),
and it reads the URC's packets from the ESP32 bridge (UART4) so it can decide for itself when
the robot may move.

    main.py           builds the hardware (pins, ports), then runs crawler_board
    crawler_board.py  the 50 Hz control cycle
    safety.py         the mode rules: RC / STOPPED / AUTONOMOUS
    bus_device.py     the Bioloid device: the control table, and the URC mailbox
    urc_link.py       the ESP32's JSON lines: to the Pi, and the mission state
    control_table.py  the register map; python/crawler/control_table.py must be a copy

Copy to the board (for example `rshell cp *.py /flash/`, leaving out the `*_test.py` files):

    main.py crawler_board.py control_table.py safety.py bus_device.py urc_link.py
    byte_queue.py Packet.py util.py encoder.py servo.py servo_decoder.py imu.py
    laser.py vl53l1x.py vl6180x.py

## The rules

- **No mission** (URC idle): RC. The transmitter drives, and the Pi's commands are ignored.
- **Mission started or paused:** stopped, with neutral outputs.
- **GO:** autonomous, as long as the Pi's commands are fresh (under `COMMAND_TIMEOUT_MS`,
  250 ms) and the URC is heard from within `LINK_TIMEOUT_S` (6 s) of its last HELLO. When
  either fails, the robot stops. Link loss latches paused until the URC says GO again.
- The link check only applies once a HELLO has been seen. URC-LARGE sends HELLOs to Crawler
  since the change in `urc-large/main/robots.cpp` (`crawler.set_says_hello(true)`), so
  rebuild and flash URC-LARGE.

The whole firmware also runs in CPython against fake hardware (`python/crawler/firmware.py`).
`python/tests/test_firmware.py` and the simulator use it.

## Things to check on the robot

- **Pins and timers** in `main.py` are carried over from the old firmware. Check each one
  with the `*_test.py` scripts: `servo_test`, `servo_decoder_test`, `imu_test`, `laser_test`.
- **`BATTERY_DIVIDER`** in `main.py` is `None`, so the voltage isn't read yet. Set it to the
  ADC pin's divider to report volts.
- **RC.** In RC mode the throttle and steering pass straight through. With no RC signal for
  100 ms, the outputs go neutral.
