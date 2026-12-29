# Crawler's STM32F405 (MicroPython)

The board drives the steering servo and ESC, reads the RC receiver, the encoder, the BNO085
(RVC mode) and the time-of-flight sensors. It is Bioloid device 140 to the Pi (UART1, 921600 baud),
and it reads the URC's packets from the ESP32 bridge (UART4) so it can decide for itself when
the robot may move.

    main.py           builds the hardware (pins, ports), then runs crawler_board
    crawler_board.py  the 50 Hz control cycle
    safety.py         the mode rules: RC / STOPPED / AUTONOMOUS
    bus_device.py     the Bioloid device: the control table, and the URC mailbox
    urc_link.py       the ESP32's JSON lines: to the Pi, and the mission state
    control_table.py  the register map; python/crawler/control_table.py must be a copy
    crystal_pin.py    outputs C14 and C15, which this MicroPython doesn't offer

To flash it, put the wheels off the ground, plug this laptop into the board's own USB port, and from
`python/` run (its help says what it needs):

    python3 -m crawler.flash            # sends what changed, checks it, restarts the board

The source is too big for the board's 95 KB, so all but main.py is precompiled. Don't copy the .py
files on by hand: they'd be loaded instead of the compiled ones.

## MicroPython itself

The board runs `firmware/WeActStudio_F405RG-1.22.0.dfu`: "MicroPython v1.22.0-dirty on
2024-03-04; WeActStudio_F405RG with STM32F405RG". It's the only copy left. Its
board definition is remade in `firmware/WeActStudio_F405RG`: [WeAct's own](https://github.com/WeActStudio/WeActStudio.STM32F4_64Pin_CoreBoard/tree/master/Examples/STM32F405/mpy/WeActStudio_F405RG)
with UART4 moved from A0 and A1 to C10 and C11. It hasn't been built yet. Its pins are PA0-PA7, PA9, PA10, PA13-PA15, PB0-PB15, PC0-PC7, PC13, LED
and SD_SW (no C14 or C15: hence `crystal_pin.py`). It has no ST7789 module.

The pins its interfaces use, read out of the .dfu's compiled code (2026-12-23):

| | Pins | On Crawler |
|---|---|---|
| UART1 | TX B6, RX B7 | the Pi |
| UART2 | TX A2, RX A3 (CTS A0, RTS A1) | |
| UART3 | TX B10, RX B11 (CTS B13, RTS B14) | |
| **UART4** | **TX C10, RX C11** | the ESP32. WeAct's are A0 and A1, which are Crawler's encoder |
| UART6 | TX C6, RX C7 | the IMU |
| I2C1 | SCL B6, SDA B7 | |
| I2C2 | SCL B10, SDA B11 | the range sensors |
| SPI1 | NSS A4, SCK A5, MISO A6, MOSI A7 | |
| SPI2 | NSS B12, SCK B13, MISO B14, MOSI B15 | |
| CAN1, CAN2 | B8 and B9, B12 and B13 | |
| SD card | C8-C12, D2; card detect A8 | |
| LED, button | B2, C13 | C13 is the back left sensor's shutdown |

UART5, I2C3 and SPI3 aren't set up. A new or wiped board
needs it before `crawler.flash`:

    # hold BOOT0, press reset (or plug in), let go: the board shows up as a DFU device
    sudo apt install dfu-util
    dfu-util -a 0 -D firmware/WeActStudio_F405RG-1.22.0.dfu
    # reset; it comes back as a MicroPython serial port

It writes only MicroPython's own flash sectors, so files already in `/flash` usually stay; a new
board has none, so then run `python3 -m crawler.flash`. To rebuild it, see "Crawler Electronics
And Sensors" in Jon's knowledge graph.

Leave the SD card slot empty: it shares C10 and C11 with the ESP32 link (UART4). With USB and the
battery both connected, switch SW_ELECTRONICS off, since the board's 5 V would join the two supplies.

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
- **`BATTERY_DIVIDER`** in `main.py` is 3.0, from the main board's resistors (R1 10K, R2 5K).
  They aren't fitted yet: once they are, set `battery_sensed` in `python/crawler/config.py`. Compare
  the volts the Pi reports with a meter on the electronics battery, and correct it if they differ.
- **RC.** In RC mode the throttle and steering pass straight through. With no RC signal for
  100 ms, the outputs go neutral.
