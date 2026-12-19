# Flashing a release image onto the H723 base controller

Status: **a procedure, not yet run on a robot.** No tag, release or flash exists (see [the release process](../bringup/h723-release-process.md)). Tool and image are the owner's decision of 18 Dec; the
first flash confirms the details (TODO(Evans) where marked).

**The rule: only an image of a tagged release (`h723-v*`) goes on a robot.** Not an ELF, BIN or HEX built on a laptop, taken from a pull request, from a branch, or from the artifact of an ordinary CI run.
Those are for the bench and Renode.

## 0. Which image

| Robot | Image (release name) | File to flash | Why |
|---|---|---|---|
| **The standard robot, 8 MHz** (the ST-LINK MCO is the clock, UART9 to the Jetson through J8, 115200 baud) | **`release-robot-uros`**: preset `Release-Robot` with libmicroros | **`oamr-<tag>-release-robot-uros.bin`** | The plain `release-robot` has **no micro-ROS client**: it cannot talk to the Jetson. |
| 921600 baud on J8 | `release-robot-921600-uros` | `oamr-<tag>-release-robot-921600-uros.bin` | **A build option until it has been tested on the real Jetson UART** (first power-up item 41); not the default. |
| The 25 MHz crystal X3 is needed (the 8 MHz MCO is missing, item 1) | none yet | none | `release-x3` is a **bench image** (USART3, no client). If X3 is ever needed on the robot, a **tested, tagged X3 + UART9 + micro-ROS image** is required first; it is not in the pipeline today. |
| Bench NUCLEO (USART3 through the ST-LINK VCP) | `release` | `oamr-<tag>-release.bin` | bench only |

**What a release does today:** the release settings file (`tools/release/settings.args`) has no wheel geometry and no approved rulings, so the image **refuses every enable** (reasons CONFIG and RULINGS): it can sit
on the robot and cannot move it. That stays so until Evans has measured and ruled ([the release process](../bringup/h723-release-process.md), "The settings of a release"). The regen thresholds of the drive in such
a release are the H-06b **trial** values 286/282 (28.6 V / 28.2 V), which exceed the 28 V maximum of the 24 V Damiao arms: **disconnect the arms electrically** for the trial (first power-up item 51).

## 1. Before anything: the tag and who does what

| Who | What |
|---|---|
| **Evans** (repository owner) | Sets the **tag protection** (a ruleset) for `h723-v*` himself: only he creates such tags, no deletion, no moving. This is a repository setting; the firmware workers and the workflow cannot set it, and it is **not set yet** as far as this document knows (TODO(Evans)). Cuts the tag after a green dry run ([release process](../bringup/h723-release-process.md), "How the owner cuts a release"). |
| **Evans, or the person he names for the session** | Downloads, checks and flashes the image, and writes the record (section 5). The firmware workers do not flash a robot. |
| The one who flashes | Has the checklist at hand ([first power-up](../bringup/h723-first-power-up-checklist.md)): the first flash of a board is item 1 to 6 first, with the wheels off the ground and a person at the emergency stop. |

## 2. Download and check (SHA-256, the whole set)

1. Open the GitHub release of the tag `h723-vX.Y.Z` and download the **complete set that `SHA256SUMS` lists**, not only the one file: all `oamr-<tag>-*.elf/.bin/.hex`, all `BUILD-INFO-*.txt` and all
   `robot-*.tar.gz`, with `SHA256SUMS` itself, into one empty directory. (The check below fails if any listed file is missing, which is the point.)
2. `sha256sum --check SHA256SUMS` in that directory. **Every line must say OK, and no file may be missing.** One that does not: stop, download again, and if it is still wrong, do not flash and tell the owner.
3. Read `BUILD-INFO-release-robot-uros.txt`: the image name, the preset (`Release-Robot`), the version (the tag), the commit (it must be the commit of the tag: `git rev-parse <tag>^{commit}` in a clone), the
   settings, the UART (`UART9`), the baud (`115200`), the client (`1`), and the hash of libmicroros.
4. **Match the Robot ELF hash:** `sha256sum oamr-<tag>-release-robot-uros.elf` must appear in `robot_output.xml` inside `robot-release-robot-uros.tar.gz` (`tar -xzOf robot-release-robot-uros.tar.gz ./robot_output.xml | grep -F <hash>`).
   That ties the file to the test run on exactly that ELF.

## 3. Flash

Tool: **STM32CubeProgrammer, command line `STM32_Programmer_CLI`** (ST, UM2237), through the SWD of the **on-board ST-LINK** (owner, 18 Dec), at the flash origin `0x08000000` of the linker script
(`FLASH (rx) : ORIGIN = 0x8000000, LENGTH = 1024K`). The syntax is that of UM2237 sections 3.2.1 (connect), 3.2.4 and 3.2.6 (write, verify, read); check it against the installed version with `STM32_Programmer_CLI -h`:

```
STM32_Programmer_CLI -c port=SWD mode=UR -w oamr-<tag>-release-robot-uros.bin 0x08000000 -v -rst
```

`-w` erases the sectors it needs and writes; `-v` (directly after `-w`) verifies the write; `-rst` resets the board. A `.bin` needs the address; a `.hex` or `.elf` carries it (then leave the address out).
Do not change option bytes with the same command (item 2 of the checklist reads them; nothing here writes them). Note the version of the tool (`STM32_Programmer_CLI --version`).

## 4. Post-flash check

1. **The flash holds the BIN (read-back):** read the flash back and compare: `STM32_Programmer_CLI -c port=SWD -r 0x08000000 <size of the .bin in bytes> readback.bin`, then `sha256sum readback.bin oamr-<tag>-release-robot-uros.bin`
   (the two hashes must be equal; `<size>` is the byte size of the .bin, `stat -c %s`). This is the check that what runs is what was tested: the write verify of `-v` alone is not the record.
2. **The boot record:** after the reset, with a debugger attached, read `board_reset_log`: `magic` = `0x4F52534C`, and `cause` as expected for a reset by the programmer or a power-up (not a watchdog: cause 4,
   unplanned 1 is a failure); and `board_base_record`: `boot_id` changes on every boot, never 0.
3. **The version:** the firmware's version string is the first 12 characters of the commit (`OAMR_FIRMWARE_VERSION`, from CMake). The micro-ROS image publishes it in `/base/status` (`firmware_version`) once the Jetson's agent
   is running: it must equal the first 12 characters of the commit in `BUILD-INFO-release-robot-uros.txt`.
4. **The image does not move the robot by itself:** until the settings file of the release has the robot's values and the owner has approved the rulings, the image refuses every enable (section 0).

## 5. The record

In the session record of the first power-up checklist write: the tag, the image name, the commit, the SHA-256 of the BIN, the date, who flashed, the probe and the version of `STM32_Programmer_CLI`, and the result of 4.1 to 4.3 (item 44).
Record what the hardware did separately from what CI showed.

## 6. What is open (TODO(Evans))

- Whether the flash is done on the robot or on the bench; whether to keep the readback hash of every flash in a log in the repository (not done).
- The baud rate of the robot's image: 115200 is the default; 921600 only after the test on the real Jetson UART (item 41).
- The tag protection of `h723-v*` (section 1), which only Evans can set.
- An arm-connected release: it needs explicitly approved regen settings in the settings file, never the trial defaults (the release build refuses them, see the release process).
