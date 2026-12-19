# ZLAC8015D: saving the settings in the drive (manual commissioning, not firmware)

**This is a manual commissioning step. The firmware never does it.** No firmware path can write the drive's store object 2010h: the
frame guard (`board_drive_frame_class()`) refuses it, a host test checks that no image source names the object except that refusal,
and the Renode tests count the writes the model receives (0 in every boot). The firmware writes the settings it needs to the drive's
**RAM** at every boot and reads them back ([zlac-drive-path](../hardware/stm32h723/zlac-drive-path.md)); the save described here is
optional and is done once, by a person, with a bench CAN tool.

## Why it can be useful

After a power cycle of the drive alone, or before the controller has finished its boot configuration, the drive holds what is in its
non-volatile memory: the factory values (2000h = 0, no communication power-down; the PDO map empty) unless they were saved. A saved
copy of the settings of zlac-drive-path.md section 2 shortens that window and lets the firmware's boot find everything already
in place (then the boot writes nothing: the record shows `downloads_sent = 0`). It changes nothing about what the firmware requires.

## Who and when

- Done by the commissioning person named by the owner (Evans decides who and when), once per drive, after the settings are final:
  the regen thresholds 2027h:03/:04, 2000h and the rulings of zlac-drive-path.md section 8.
- **Wheels off the ground, current-limited supply, the controller held in reset** (NRST low) or its CAN1 transceiver disconnected, so that the firmware's read-back
  requests do not interleave with the bench tool's frames. Nothing else on the bus. 500 kbit/s, drive node 1.
- With a bench CAN tool: `cansend` of can-utils on a SocketCAN adapter, or PEAK PCAN-View. Frames are standard identifiers, classic CAN, 8 data bytes.

## Procedure

1. **Read what the drive holds now** (expedited SDO upload requests, COB-ID 0x601, command 0x40; the answer is 0x581 with command 0x43, 0x4B or 0x4F for 4, 2 or 1 bytes).
   For each object of zlac-drive-path.md section 2, with the index little-endian in bytes 1 and 2 and the sub-index in byte 3, for example 2000h:0:
   `cansend can0 601#4000200000000000`; 2027h:03: `cansend can0 601#4027200300000000`. Write the value read next to the table.
2. **Write the settings** that are not as wanted, one object at a time (expedited download, 2 bytes: command 0x2B; 1 byte 0x2F; 4 bytes 0x23; value little-endian in bytes 4 to 7);
   for example 2000h = 250 ms (0x00FA): `cansend can0 601#2B002000FA000000`. The drive answers 0x581 with `60 <index> <sub> 00 00 00 00`; a first byte 0x80 is an abort (read the code and stop).
   Read each object back (step 1) and compare.
3. **Save.** One expedited download to 2010h:0 (2 bytes): `cansend can0 601#2B102000<VV><VV>0000`, where `<VV><VV>` is **the store command of the ZLAC8015D V4.2 manual (TODO(Evans): it is not in this repository; the SIL
   emulator of the platform repository treats the value 1 as "save", which is unverified; CiA 301 object 1010h uses the 4-byte signature "save" instead)**. Wait for the answer `60 10 20 00 ...`. Do not repeat it: the number of write cycles of the drive's memory is in its manual (TODO(Evans)).
4. **Verify the save.** Power-cycle **the drive only** (the controller stays in reset), read every object of step 1 again.
   Each must equal the value saved. Record the values and the date in the evidence document of the session.
5. **Return to the firmware.** Release the controller, power it, and read `board_drive_record`: the state must reach "configured, disabled" with `downloads_sent = 0` (nothing needed to be written) and no fault.
   If the record names a read-back mismatch, an object differs from the expected value: that is a ruling for the owner, not a reason to save again.

## What this document does not give

The store command value, the list of objects the drive keeps in a save, and the endurance of its memory: the V4.2 manual has them and the owner confirms them (TODO(Evans)).
