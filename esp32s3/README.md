# Crawler's ESP32-S3 (XIAO): the URC bridge

This is URC-LARGE's peer (`urc-large/peer/urc_peer/`), unchanged. It bridges ESP-NOW and a
UART: each JSON line from a URC goes out on the UART with `"urc"` (the sender's MAC) added.
Each line from the robot goes to the URC named in its `"to"`, or else to the one heard from
last. Lines longer than 250 bytes are split into fragments (`frag.py`) and put back together
on the far side.

Wiring: TX 43 and RX 44 go to the STM32's UART4 at 1 Mbaud. The LED is on 21.

Install (MicroPython for the ESP32-S3 already on the board):

    rshell -p /dev/ttyACM0 cp main.py telemetry.py frag.py boot.py /pyboard/

The URC it talks to first is `URC_MAC_ADDRESS` in `main.py` (URC-LARGE, 28:84:85:87:ba:74).
To update the bridge, copy the files from `urc-large/peer` again.
