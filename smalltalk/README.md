# Crawler's boards in Smalltalk

What the MicroPython in `../stm32f405` does, for [MicroSmalltalk](https://github.com/JonHylands/MicroSmalltalk).
It has not driven the robot yet; the robot runs the MicroPython version.

- `stm32f405/`: the program of the STM32F405, a device for MicroSmalltalk's tools. 50 times a
  second it decides whether the receiver, the bus master (the Pi) or nobody drives.
- `make test`: its tests, the simulator's firmware tests, and a comparison with the
  MicroPython firmware on random input.
- `make flash`: put its table and program on a board that has MicroSmalltalk's firmware.

The code follows `STYLE.md` in MicroSmalltalk.

MicroSmalltalk and robot-common have to be in the folders beside Crawler's.
