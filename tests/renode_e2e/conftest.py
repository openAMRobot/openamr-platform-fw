# SPDX-License-Identifier: MIT
"""One rig per image per session; the scenarios run in file order on the same boot.

Artifacts: $OAMR_E2E_OUT (default build/renode_e2e/out)/<image>/ for the shared boot and
<image>-reset-<cause>/ for the extra boots of the reset-cause test. Each holds renode.log,
vcan0/vcan1 candump -L traces, agent-N.log, ctl017_sim.log and topics.jsonl; results.jsonl
there gets one line per assertion group (scenario, verdict, evidence)."""
import json
import os
import time
from pathlib import Path

import pytest

import rig

OUT = Path(os.environ.get("OAMR_E2E_OUT", rig.CACHE / "out"))
IMAGES = [i for i in os.environ.get("OAMR_E2E_IMAGES", "a,b").split(",") if i]


def pytest_generate_tests(metafunc):
    if "image" in metafunc.fixturenames:
        metafunc.parametrize("image", IMAGES, scope="session")


@pytest.fixture(scope="session")
def boot(image):
    missing = rig.missing_prerequisites(image)
    if missing:
        pytest.skip("NOT RUN: missing " + ", ".join(missing))
    r = rig.Rig(image, OUT / image)
    try:
        st = r.ros.wait_msg("/base/status", timeout=120)
        if st is None:
            pytest.fail(f"no /base/status within 120 s; artifacts in {r.out}")
        r.t_first_status = time.time()
        # Known fw8 defect: the image never sends NMT start to the lift node 0x10.
        r.lift_nmt_start()
        r.t_lift_nmt = time.time()
        time.sleep(3.0)
        yield r
    finally:
        r.stop()


@pytest.fixture
def record(boot, request):
    """record(**evidence): append one line for this test to results.jsonl in the run dir."""
    def _rec(**evidence):
        with open(boot.out / "results.jsonl", "a", encoding="utf-8") as f:
            f.write(json.dumps({"test": request.node.name, **evidence}, default=str) + "\n")
    return _rec
