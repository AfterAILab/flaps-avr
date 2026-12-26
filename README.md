# AfterAI Flaps AVR Chip

AVR chip is on both Leader PCBs and Follower PCBs.

We developed this software based on `unit` directory of [davidkingsman/split-flap](https://github.com/davidkingsman/split-flap). Here are some of the major changes we have made:

- Store offset in AVR chip
- Expanded the I2C address space for AVR chips
  - More AVR chips means more current, so be careful if you connect more than 16 units.

## Flash a Unit over Serial

This works with a 3.3 V USB serial adapter, as long as the AVR chip still has its bootloader. It keeps the saved offset, but cannot change fuses.

1. Build the program, so that `out/AVR.ino.hex` exists.
2. Turn off the display and unplug the unit from the other boards.
3. Connect the adapter to `J2`: GND to GND, 3V3 to 3V3, TX to RX and RX to TX. Never use 5 V. Leave RST unconnected.
4. Run `./flash-serial.sh write` and tap AVR RESET once when it asks. Without `write`, it only checks the connection.

If the adapter is not `/dev/cu.usbserial-0001`, set its path: `PORT=/dev/cu.example ./flash-serial.sh write`.
