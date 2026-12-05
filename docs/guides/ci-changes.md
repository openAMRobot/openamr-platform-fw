# Proposed CI changes

The night-shift agents may not edit `.github/`. The changes below are proposals for a
maintainer to apply.

## Renode end-to-end job (fw7-renode-e2e)

This runs `tools/renode/run_e2e.sh` (see `docs/guides/renode-e2e.md`) nightly and on manual
dispatch. It does not run on every push: the first run builds libmicroros twice (about
30 min) and the scenarios take about 5 min. Later runs restore the cache.

Proposed file `.github/workflows/renode-e2e.yml`:

```yaml
name: renode-e2e
on:
  schedule:
    - cron: "30 2 * * *"
  workflow_dispatch:
permissions:
  contents: read
jobs:
  e2e:
    runs-on: ubuntu-24.04
    timeout-minutes: 90
    env:
      OAMR_E2E_CACHE: ${{ github.workspace }}/build/renode_e2e
    steps:
      - uses: actions/checkout@v4
      - name: Packages
        run: |
          sudo apt-get update -q
          sudo apt-get install -y -q gcc-arm-none-eabi libnewlib-arm-none-eabi can-utils \
            python3-can python3-pytest ninja-build linux-modules-extra-$(uname -r)
      - uses: ros-tooling/setup-ros@v0.7
        with:
          required-ros-distributions: jazzy
      - name: Cache (Renode, libmicroros, ctl017_sim)
        uses: actions/cache@v4
        with:
          path: |
            build/renode_e2e/renode_1.16.1-dotnet_portable
            build/renode_e2e/uros_a
            build/renode_e2e/uros_b
            build/renode_e2e/ubfw
          key: renode-e2e-${{ hashFiles('tools/uros/**', 'tools/renode/run_e2e.sh') }}
      - name: Run
        run: tools/renode/run_e2e.sh -q --junitxml=$OAMR_E2E_CACHE/junit.xml
      - name: Artifacts
        if: always()
        uses: actions/upload-artifact@v4
        with:
          name: renode-e2e
          path: |
            build/renode_e2e/out
            build/renode_e2e/junit.xml
          retention-days: 14
```

Notes:

- vcan needs the `vcan` kernel module. GitHub's Ubuntu 24.04 runners have it in
  `linux-modules-extra`; the script runs `sudo modprobe vcan`.
- The agent runs in docker with `--net host --privileged -v /dev:/dev` so that it can open
  the Renode pty. Hosted runners allow this.
- A failure is a FAIL with its traces in the artifact. A missing tool makes the tests
  skip with "NOT RUN: missing ...", so the job does not fail silently: check the summary.
