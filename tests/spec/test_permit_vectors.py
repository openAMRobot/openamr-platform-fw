"""The lift permit vectors of platform-fw #84 (tests/spec/vectors/permit_*.yaml), checked two ways.

1. against the reference model tools/spec/model.py (the specification): the vectors and the model agree, a changed expectation is
   detected, every parameter is named and marked, an unconfigured producer never permits;
2. against the firmware's C code (firmware/safety/src/base_permit.c) through tests/host/safety/permit_vector_driver.c, built here with
   the host C compiler with AddressSanitizer and UndefinedBehaviourSanitizer, warnings as errors.

Adapted from tests/spec/test_vectors.py and tests/spec/test_c_vectors.py of #84; the state machine parts are not carried (the base
state machine is not part of the H723 phase 3). The vectors are not changed. Test oracle, not a safety function.
"""
import copy
import os
import pathlib
import shutil
import subprocess
import sys
import tempfile

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools" / "spec"))
import model  # noqa: E402

VECTORS = [(p, v) for p, v in model.load_vectors() if v.get("kind") in ("permit_base", "permit_ctl017")]
BASE_VECTORS = [(p, v) for p, v in VECTORS if v["kind"] == "permit_base"]
SAFETY = ROOT / "firmware" / "safety"
CC = os.environ.get("CC", shutil.which("gcc") or shutil.which("cc") or "cc")
CFLAGS = ["-std=c11", "-Wall", "-Wextra", "-Werror", "-Wconversion", "-O1", "-g", "-fsanitize=address,undefined",
          "-fno-sanitize-recover=all", "-fno-omit-frame-pointer"]


def _iter_steps(vec):
    for case in vec.get("cases", [vec]):
        yield from case["steps"]


def _flatten(vec):
    if "cases" in vec:
        for case in vec["cases"]:
            sub = {**{k: v for k, v in vec.items() if k != "cases"}, **case}
            sub["id"] = f"{vec['id']}/{case['id']}"
            yield sub
    else:
        yield vec


def test_there_are_ten_permit_vectors():
    assert len(VECTORS) == 10
    assert len(BASE_VECTORS) == 7


@pytest.mark.parametrize("path,vec", VECTORS, ids=[p.stem for p, _ in VECTORS])
def test_vector_consistent_with_model(path, vec):
    errs, _ = model.run_vector(vec)
    assert not errs, "\n".join(errs)


@pytest.mark.parametrize("path,vec", VECTORS, ids=[p.stem for p, _ in VECTORS])
def test_permit_mutation_is_detected(path, vec):
    """Flip one expected permit or lift state in a copy; the model must disagree."""
    mutated = copy.deepcopy(vec)
    for step in _iter_steps(mutated):
        exp = step.get("expect") or {}
        if "permit" in exp:
            exp["permit"] = not exp["permit"]
            break
        if "lift" in exp:
            exp["lift"] = "MOVING" if exp["lift"] == "IDLE" else "IDLE"
            break
    else:
        raise AssertionError("vector has no permit or lift expectation")
    errs, _ = model.run_vector(mutated)
    assert errs


def test_permit_parameters_are_named_and_marked():
    for path, vec in VECTORS:
        status = vec.get("param_status") or {}
        assert set(vec["params"]) == set(status), path.name


def test_every_vector_asks_for_stowed_only():
    """OD-6: the vectors carry approved_poses [STOWED]; the C driver refuses any other set (exit status 3)."""
    for path, vec in BASE_VECTORS:
        assert vec["params"]["approved_poses"] == ["STOWED"], path.name


def test_permit_unconfigured_never_permits():
    base = model.BasePermitModel({})
    assert base.step(0.0, [])["permit"] is False
    assert base.reason == "NOT_CONFIGURED"
    ctl = model.CtlPermitModel({})
    out = ctl.step(0.0, [{"event": "producer_session", "params": {"session": "S"}},
                         {"event": "permit", "params": {"seq": 1, "value": True, "session": "S"}},
                         {"event": "cmd", "params": {"kind": "MOVE_TO_STOP"}}])
    assert out["lift"] == "IDLE" and out["reject"] == "NOT_CONFIGURED"


def test_base_permit_reasons_all_exercised():
    seen = set()
    for _, vec in BASE_VECTORS:
        for step in _iter_steps(vec):
            r = (step.get("expect") or {}).get("reason")
            if r:
                seen.add(r)
    assert {"BASE_MOVING", "BASE_FEEDBACK_INVALID", "BASE_STOP_NOT_QUALIFIED", "ARM_STATUS_MISSING", "ARM_STATUS_STALE",
            "ARM_POSE_UNSAFE", "ARM_MOTION_ACTIVE", "ARM_CONTROLLER_FAULT", "BASE_FAULT", "CTL017_LINK_LOST", "OK"} <= seen


# ---- the firmware's C code against the same vectors -----------------------------------------------------------------------------

POSES = ["UNKNOWN", "STOWED", "CARRY", "OTHER"]
SRC = {"left": 0, "right": 1, "arms": 2}


@pytest.fixture(scope="module")
def permit_driver():
    out = pathlib.Path(tempfile.mkdtemp(prefix="oamr-safety-")) / "permit_vector_driver"
    subprocess.run([CC, *CFLAGS, f"-I{SAFETY / 'include'}", str(SAFETY / "src" / "base_permit.c"),
                    str(ROOT / "tests" / "host" / "safety" / "permit_vector_driver.c"), "-o", str(out), "-lm"], check=True)
    return out


def _us(seconds):
    return int(round(float(seconds) * 1e6))


def _pose(x):
    return POSES.index(x) if x in POSES else 0


def _permit_lines(vec):
    """Tokenise a permit_base vector for permit_vector_driver.c (sessions mapped to integers, defaults as in BasePermitModel)."""
    raw = vec.get("params") or {}
    p = {k: model.eval_expr(v, raw) for k, v in raw.items()}
    sessions = {}

    def sid(x):
        return sessions.setdefault(x, len(sessions) + 1) if x is not None else 0

    if all(k in p for k in model.PERMIT_PARAMS_BASE):
        mask = sum(1 << POSES.index(x) for x in p["approved_poses"] if x in POSES)
        lines = [f"cfg {p['stop_v_max']} {p['stop_w_max']} {_us(p['stop_hold_s'])} "
                 f"{_us(p['wheel_stale_s'])} {_us(p['arm_stale_s'])} {p['track_m']} {mask}"]
    else:
        lines = ["nocfg"]
    plan = []
    for step in vec["steps"]:
        lines.append(f"t {_us(model.eval_expr(step.get('t', 0), raw))}")
        for e in step.get("events", []):
            a = {k: model.eval_expr(v, p) for k, v in (e.get("params") or {}).items()}
            n = e["event"]
            if n == "boot":
                lines.append("boot")
            elif n == "source_session":
                lines.append(f"session {SRC[a['source']]} {sid(a['session'])}")
            elif n == "base_fault":
                lines.append(f"fault {int(bool(a.get('active', True)))}")
            elif n == "ctl017_link":
                lines.append(f"link {int(bool(a.get('ok', True)))}")
            elif n == "tick":
                lines.append("tick")
            elif n == "wheel":
                lines.append(f"wheel {SRC[a['side']]} {sid(a.get('session'))} {a.get('seq', 0)} "
                             f"{int(bool(a.get('valid', True)))} {float(model.eval_expr(a.get('v', 0), p))}")
            elif n == "arms":
                arm = []
                for side in ("left", "right"):
                    st = a.get(side) or {}
                    arm += [_pose(st.get("pose", "UNKNOWN")), int(bool(st.get("moving", True))),
                            int(bool(st.get("fault", False)))]
                lines.append(f"arms {sid(a.get('session'))} {a.get('seq', 0)} {int(bool(a.get('valid', True)))} "
                             + " ".join(str(x) for x in arm) + f" {_pose(a.get('bimanual', 'UNKNOWN'))}")
            else:
                raise AssertionError(f"unknown permit event {n}")
        lines.append("eval")
        plan.append(step.get("expect") or {})
    return lines, plan


C_VECTORS = [v for _, vec in BASE_VECTORS for v in _flatten(vec)]


@pytest.mark.parametrize("vec", C_VECTORS, ids=[v["id"] for v in C_VECTORS])
def test_c_base_permit_matches_vector(permit_driver, vec):
    lines, plan = _permit_lines(vec)
    proc = subprocess.run([str(permit_driver)], input="\n".join(lines) + "\n", capture_output=True, text=True)
    assert proc.returncode == 0, proc.stderr
    out = proc.stdout.splitlines()
    errs = []
    for i, (exp, line) in enumerate(zip(plan, out)):
        f = line.split("|")
        actual = {"permit": f[0].strip() == "1", "reason": f[1].strip(),
                  "stop_request": f[2].strip() == "1", "rejections": f[3].split()}
        errs += model._compare(exp, actual, f"{vec['id']} step {i}")
    assert len(out) == len(plan)
    assert not errs, "\n".join(errs)


def test_driver_refuses_a_pose_set_other_than_stowed(permit_driver):
    proc = subprocess.run([str(permit_driver)], input="cfg 0.01 0.02 500000 100000 200000 0.5 6\n", capture_output=True, text=True)
    assert proc.returncode == 3
