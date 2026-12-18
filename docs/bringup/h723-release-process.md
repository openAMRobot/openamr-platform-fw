# H723 base controller: the release process

**Only an image of a tagged release goes on the robot.** An ELF, BIN or HEX built on a laptop, taken from a pull request, from the artifact of an ordinary CI run or from a branch is for the
bench and for Renode, never for the robot. A tagged release is the only place where the files that were flashed, the tests that were run on them and the commit they were built from are tied together
in one set that anyone can check.

The workflow is [firmware-release.yml](../../.github/workflows/firmware-release.yml). This page is what it does, how to run it without releasing anything, how to cut a release, and how to check
what was flashed. The worker that wrote it has not created a tag or a release: that is the owner's decision.

## What a tag does

A tag **`h723-vX.Y.Z`** (an optional suffix is allowed, `h723-v1.0.0-rc1`) pushed to the repository starts the workflow, which does four things on exactly the tagged commit:

1. **Plan.** The tag must be `h723-vX.Y.Z[-suffix]` and its commit must be on `main`. Anything else stops here with the reason.
2. **Build** (six jobs, one per image, Arm GNU Toolchain 13.2.rel1 with the pinned SHA-256, CMake presets of `boards/stm32/OpenAMRobot`, **Release** configuration): `release`, `release-x3` (25 MHz crystal),
   `release-robot`, `release-robot-921600` (UART9 to the Jetson) and the two with the micro-ROS client, `release-robot-uros` and `release-robot-921600-uros` (they link the cached `libmicroros` of
   [tools/uros](../../tools/uros/README.md)). Each gives an ELF, a BIN and a HEX, named `oamr-<tag>-<image>.<ext>`, and a `BUILD-INFO` text (preset, settings, commit, compiler, hash of libmicroros).
3. **Test.** The full Renode suite (`tests/renode/robot/oamr_boot.robot`) runs **on exactly the ELF that was just built and is published**, not on a separate build; the job then checks that the hash
   of that ELF is written in the Robot output (`robot_output.xml`), and the assembly job checks it again on the files of the set. The micro-ROS images run the tests tagged `uros` against a real
   micro-ROS agent and a ROS 2 Jazzy node; the other images run the rest. A red test stops the release: nothing is published.
4. **Publish.** The assembly job collects the images of the six jobs, the `BUILD-INFO` and the Robot report, log and output of each image (`robot-<image>.tar.gz`), writes `SHA256SUMS` for every file,
   runs `sha256sum --check` on it, and only then creates the GitHub release for the tag with these files and `RELEASE-NOTES.md`.

## The settings of a release

The numbers that the robot needs (wheel radius, track, counts per revolution, signs, the acceleration and angular limits, the owner's rulings) are in
[tools/release/settings.args](../../tools/release/settings.args), one `NAME=VALUE` per line, passed to CMake and to the tests. **It is empty today on purpose.** A release built from it has no
geometry and the rulings are not approved, so the drive configures and reads back and **refuses every enable** (reasons CONFIG and RULINGS): such an image can sit on the robot and cannot move it. The
owner fills the file after the first power-up (checklist items 16, 27, 32) and after the rulings, in a commit that is reviewed like any other; `OAMR_BRINGUP_TEST_VALUES` is rejected by the
workflow, because it is for the Renode test images only. TODO(Evans): the values, the rulings, and the decision which image is the robot's (the UART and the baud: item 41).

## Run it without releasing: the dry run

The workflow runs the whole pipeline and stops before the step that would create the release when the trigger is **not** a tag:

- on a pull request that touches `.github/workflows/firmware-release.yml`, `firmware-microros-lib.yml`, `tools/release` or `tools/uros`;
- by hand: Actions, "Firmware release (STM32H723)", **Run workflow**, branch of your choice, `dry_run` left on (the default). A manual run on a branch is always a dry run.

A dry run uses the version `h723-v0.0.0-dryrun.<commit>`, builds, tests and assembles the set, checks SHA256SUMS, and keeps the set as the artifact **release-set** of the run (the step summary shows
SHA256SUMS). Nothing is published and no tag is needed. A dry run is not a release and its files are not for the robot.

## How the owner cuts a release

1. The commit is on `main` and its CI is green. The settings file has the values the robot needs (or is still empty: a release that refuses to enable is allowed and useful for the bench).
2. Run a dry run on that commit (above) and read the Robot result.
3. `git tag -a h723-v1.0.0 <commit>` and `git push origin h723-v1.0.0`. Protecting the `h723-v*` tags (a repository ruleset: only the owner creates them, no deletion, no moving, so that a tag cannot be re-pointed after the release is built) is **a setting that Evans makes himself** in the repository; nobody else can, and the pipeline does not do it ([flashing procedure](../flashing/h723-flash-release-image.md) 1).
4. Wait for the workflow. The release appears with the set. If the workflow fails, nothing is published; fix, and use the next version (do not move the tag).

## How to check what is on the robot

1. Download the files of the image from the release page together with `SHA256SUMS`, and run **`sha256sum --check SHA256SUMS`** (all files must say OK).
2. Flash the **BIN** or **HEX** of the image (or the ELF) of the checked set. The ELF hash is the one written in `robot-<image>.tar.gz` (`robot_output.xml` contains it): the file flashed is the file that
   was tested. The tool and the procedure are in [the flashing procedure](../flashing/h723-flash-release-image.md) (the tool is a proposal until the first flash; TODO(Evans)).
3. Write the tag and the image name in the session record of the first power-up checklist (item 44).

## What a release is not

Renode is not the robot: [renode-h723](../guides/renode-h723.md) says what its tests prove and what they do not. A release proves that these files were built from this commit with these
inputs and that the suite passed on them in the model. It does not prove anything about the drive, the brakes, the wiring, the Jetson, or the micro-ROS agent of the robot. The library
`libmicroros` is built from pinned inputs, but the ROS 2 repositories that the micro-ROS tools clone are not pinned by upstream: the set carries the `BUILD-INFO` with the hash of the library, and the CI
run keeps `built_packages` (the commit of each repository that went in).
