# H723 base controller, Phase 2 step 2.5: the release pipeline, dry-run evidence

What the pipeline does and how the owner uses it: [h723-release-process](h723-release-process.md). The workflow is `.github/workflows/firmware-release.yml`. **No tag and no release was created by this work**: the
step that creates a release (`gh release create`, only for a push of a tag `h723-v*` or a manual run on a tag with `dry_run` off) has never run, and the tag rules of the plan job (the tag is `h723-vX.Y.Z[-suffix]`, the commit
is on `main`) have not been exercised either, because a pull request is a dry run. Both are the first thing to check at the first real tag.

## Commits

| Commit | Content |
|---|---|
| `8fe0d53` | the workflow, `tools/release/settings.args` (empty on purpose), the process document, first power-up item 44 (36 before the merge of the BMS branch) |
| `2432878` | micro-ROS margin on a busy runner (the first dry run lost one session on the 115200 image; see the 2.4 evidence): 0.08 s of wall clock per 0.05 s of model time, 5 s before failed publishes end a session |
| `6c08e78` | the assembly job read `robot_output.xml` with `grep -q` under `pipefail` (broken pipe): `grep -F` reads to the end |

## The dry run of `6c08e78` (run 50205630201, trigger: pull request)

| Job | Result |
|---|---|
| Plan (version `h723-v0.0.0-dryrun.<commit>`, no publish) | [green](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50205630201/job/154837316030) |
| release (`Release`, 8 MHz, USART3) | [green](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50205630201/job/154837397323) |
| release-x3 (25 MHz crystal) | [green](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50205630201/job/154837397261) |
| release-robot (UART9, 115200, no client) | [green](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50205630201/job/154837397297) |
| release-robot-921600 (UART9, 921600, no client) | [green](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50205630201/job/154837397265) |
| release-robot-uros (UART9, 115200, micro-ROS client) | [green](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50205630201/job/154837397281) |
| release-robot-921600-uros (UART9, 921600, micro-ROS client) | [green](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50205630201/job/154837397327) |
| Assemble the release set (dry run) | [green](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50205630201/job/154839786084): SHA256SUMS written and checked, every Robot output names the hash of the ELF of the set, the set kept as the artifact `release-set`, "Create the release" skipped |

Each image job builds the Release configuration from `tools/release/settings.args` (empty: no wheel geometry, rulings open, the drive refuses every enable), checks that the ELF is the file the Renode suite then
runs (the micro-ROS images against the real agent), and uploads the ELF, BIN, HEX, BUILD-INFO, SHA-256 and the Robot output. The motion tests skip on these images (they need the test settings that a release must
not have); the micro-ROS image at 115200 ran 3 tests OK and skipped 59 (the rates, the agent restart and the link load ran; the command over ROS and the Debug-only hang test skipped).

## The other jobs of the same commit (all green)

| Job | Run |
|---|---|
| Renode boot tests, six images | [job](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50205630199/job/154837316287) |
| Renode micro-ROS tests, three images | [job](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50205630199/job/154837395977) |
| STM32H723 Release / Debug | [Release](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50205630228/job/154837316377) / [Debug](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50205630228/job/154837316004) |
| Host module tests | [job](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50205630215/job/154837315521) |

The pull request is a dry run of the release workflow by design (its trigger paths include the workflow itself); the earlier dry runs (§8fe0d53§, §2432878§) were red once each for the reasons in the table above.

## What is not proven

The publish step; the tag and "on main" rules; that a release made of these files is flashable in the way the owner will flash it (BIN, HEX or ELF with which tool: TODO(Evans)); that a protected tag ruleset exists
(TODO(Evans)); the settings of the first real release (TODO(Evans): the numbers of items 16, 27 and 32 of the first power-up checklist and the rulings).
