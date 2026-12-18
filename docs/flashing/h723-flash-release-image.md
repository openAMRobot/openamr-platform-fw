# Flashing a release image onto the H723 base controller

Status: **a procedure, not yet run on a robot.** No tag, release or flash exists today (see [the release process](../bringup/h723-release-process.md)). The flash tool named below is a **proposal**
(TODO(Evans): confirm the tool and the probe on the first flash); the rest follows from the release process and the first power-up checklist.

**The rule: only an image of a tagged release (`h723-v*`) goes on a robot.** Not an ELF, BIN or HEX built on a laptop, taken from a pull request, from a branch, or from the artifact of an ordinary CI run.
Those are for the bench and Renode.

## 1. Before anything: the tag and who does what

| Who | What |
|---|---|
| **Evans** (repository owner) | Sets the **tag protection** (a ruleset) for `h723-v*` himself: only he creates such tags, no deletion, no moving. This is a repository setting; the firmware workers and the workflow cannot set it, and it is **not set yet** as far as this document knows (TODO(Evans)). Cuts the tag after a green dry run ([release process](../bringup/h723-release-process.md), "How the owner cuts a release"). |
| **Evans, or the person he names for the session** | Downloads, checks and flashes the image, and writes the record (section 5). The firmware workers do not flash a robot. |
| The one who flashes | Has the checklist at hand ([first power-up](../bringup/h723-first-power-up-checklist.md)): the first flash of a board is item 1 to 6 first, with the wheels off the ground and a person at the emergency stop. |

## 2. Download and check (SHA-256)

1. Open the GitHub release of the tag `h723-vX.Y.Z` and download, for **one** image (the robot's image: TODO(Evans), the choice of image and of the baud rate is open, first power-up item 41): `oamr-<tag>-<image>.bin`
   (or `.hex`, `.elf`), its `BUILD-INFO` and `SHA256SUMS`. Download them all into one empty directory.
2. `sha256sum --check SHA256SUMS` in that directory. **Every file must say OK.** One that does not: stop, download again, and if it is still wrong, do not flash and tell the owner.
3. Read `BUILD-INFO`: the tag, the commit, the preset and settings, the compiler. The commit must be the one of the tag (`git rev-parse <tag>^{commit}` in a clone of the repository).
4. The Robot report of the same release (`robot-<image>.tar.gz`) has the hash of the ELF that the tests ran on: it must be the hash of the `.elf` of the set. (This ties the file to its tests.)

## 3. Flash

Tool (proposal): **STM32CubeProgrammer, command line `STM32_Programmer_CLI`** (ST, UM2237), through the SWD of the ST-LINK of the board, at the flash origin `0x08000000` of the linker script
(`FLASH (rx) : ORIGIN = 0x8000000, LENGTH = 1024K`). The syntax is that of UM2237 sections 3.2.1 (connect), 3.2.4 and 3.2.6 (write, verify, read); check it against the installed version with `STM32_Programmer_CLI -h`:

```
STM32_Programmer_CLI -c port=SWD mode=UR -w oamr-<tag>-<image>.bin 0x08000000 -v -rst
```

`-w` erases the sectors it needs and writes; `-v` (directly after `-w`) verifies the write; `-rst` resets the board. A `.bin` needs the address; a `.hex` or `.elf` carries it (then leave the address out).
Do not change option bytes with the same command (item 2 of the checklist reads them; nothing here writes them).

## 4. Post-flash check

1. **The flash holds the file:** read it back and compare the hash with the BIN: `STM32_Programmer_CLI -c port=SWD -r 0x08000000 <size of the .bin in bytes> readback.bin`, then `sha256sum readback.bin oamr-<tag>-<image>.bin` (the two
   hashes must be equal; `<size>` is the byte size of the .bin).
2. **The boot record:** after the reset, with a debugger attached, read `board_reset_log`: `magic` = `0x4F52534C`, and `cause` as expected for a reset by the programmer or a power-up (not a watchdog: cause 4, unplanned 1 is a failure). On a
   micro-ROS image read `board_base_record` (`boot_id` changes on every boot, never 0).
3. **The version:** the firmware's version string is the first 12 characters of the commit (`OAMR_FIRMWARE_VERSION`, from CMake). A micro-ROS image publishes it in `/base/status` (`firmware_version`):
   it must equal the first 12 characters of the commit in `BUILD-INFO`. An image without micro-ROS has no console: the readback hash of step 1 is the check.
4. **The image does not move the robot by itself:** until the settings file of the release has the robot's values and the owner has approved the rulings, the image refuses every enable (the release process, "The settings of a release").

## 5. The record

In the session record of the first power-up checklist write: the tag, the image name, the commit, the SHA-256 of the BIN, the date, who flashed, the probe and the version of `STM32_Programmer_CLI`, and the result of 4.1 to 4.3 (item 44).

## 6. What is open (TODO(Evans))

- The tool (STM32CubeProgrammer is the proposal), the probe (the ST-LINK of the board is assumed) and whether the flash is done on the robot or on the bench.
- Which image of the six is the robot's, and the baud rate of its UART (115200 default; 921600 only after the test on the real Jetson UART, item 41).
- The tag protection of `h723-v*` (above), which only Evans can set.
- Whether to read back and keep the hash of every flash in a log in the repository (not done).
