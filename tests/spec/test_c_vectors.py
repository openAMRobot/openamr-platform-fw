"""Replays every #50 vector against the firmware C code (firmware/safety) with the #50
comparator, and reports the transition-table coverage the C code reaches.

State machine vectors go through tests/host/safety/sm_vector_driver.c; permit vectors
through tests/host/safety/permit_vector_driver.c. Both are built by this test with the
host C compiler. LANE H DRAFT test evidence, not a safety function itself.
"""
import copy
import json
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

SPEC = model.load_yaml(model.SPEC)
VECTORS = model.load_vectors()
EVENTS = list(SPEC["events"].keys())
PARAM_INDEX = {"cause": ["POWER_ON", "WATCHDOG", "SOFTWARE"],
               "subcause": ["MISSING", "STALE", "IMPLAUSIBLE", "RESET_HIGH"],
               "kind": ["COMMS", "CONFIG"]}
SAFETY = ROOT / "firmware" / "safety"
CC = os.environ.get("CC", shutil.which("gcc") or shutil.which("cc") or "cc")
CFLAGS = ["-std=c11", "-Wall", "-Wextra", "-Werror", "-Wconversion", "-O1"]


def _build(driver: str) -> pathlib.Path:
    out = pathlib.Path(tempfile.mkdtemp(prefix="oamr-safety-")) / driver
    # Pure modules only (no CAN, no drive): the state machine and the permit.
    srcs = [str(SAFETY / "src" / n) for n in ("safety_sm.c", "safety_sm_table.c", "base_permit.c")]
    subprocess.run([CC, *CFLAGS, f"-I{SAFETY / 'include'}", *srcs,
                    str(ROOT / "tests" / "host" / "safety" / f"{driver}.c"), "-o", str(out), "-lm"],
                   check=True)
    return out


@pytest.fixture(scope="module")
def sm_driver():
    return _build("sm_vector_driver")


@pytest.fixture(scope="module")
def permit_driver():
    return _build("permit_vector_driver")


def _flatten(vec):
    if "cases" in vec:
        for case in vec["cases"]:
            sub = {**{k: v for k, v in vec.items() if k != "cases"}, **case}
            sub["id"] = f"{vec['id']}/{case['id']}"
            yield sub
    else:
        yield vec


def _encode_event(e):
    name = e["event"]
    p = e.get("params") or {}
    param = 0
    for k, values in PARAM_INDEX.items():
        if k in p:
            param = values.index(p[k])
    return (f"{name} {param} {int(p.get('session') == 'old')} {int(p.get('seq') == 'replay')} "
            f"{int(bool(p.get('queued', False)))}")


def _parse(line):
    head, reasons, mask, first, results, errs = [x.strip() for x in line.split("|")]
    h = head.split()
    return {
        "state": h[0],
        "latches": dict(zip(("reset_seen", "ui_stop", "jetson_stop", "wcm_latched", "interlock_latched"),
                            (x == "1" for x in h[1:6]))),
        "outputs": {"motor": h[6], "lamp": "ON" if h[7] == "1" else "OFF",
                    "charge_request": "ON" if h[8] == "1" else "OFF"},
        "motion_admissible": h[9] == "1",
        "reasons": reasons.split(),
        "reason_mask": mask.split(),
        "first_reason": None if first == "-" else first,
        "results": results.split(),
    }, int(errs)


def run_sm_vector_c(drv, vec):
    params = vec.get("params") or {}
    lines = [f"init {int(bool(params.get('wcm_blocks_run')))}"]
    plan = []
    for step in vec["steps"]:
        for k, v in (step.get("inputs") or {}).items():
            lines.append(f"in {k} {int(bool(v))}")
        evs = step.get("events", [])
        lines.append(f"step {len(evs)} " + " ".join(_encode_event(e) for e in evs))
        plan.append(step.get("expect") or {})
    lines.append("cov")
    out = subprocess.run([str(drv)], input="\n".join(lines) + "\n", capture_output=True, text=True,
                         check=True).stdout.splitlines()
    errs = []
    for i, (exp, line) in enumerate(zip(plan, out)):
        actual, spec_errs = _parse(line)
        where = f"{vec['id']} step {i}"
        if spec_errs:
            errs.append(f"{where}: C state machine reported {spec_errs} specification error(s)")
        errs += model._compare(exp, actual, where)
    cov_rows, visited = out[-1].split("|")
    return errs, set(cov_rows.split()), int(visited)


SM_VECTORS = [v for _, vec in VECTORS if vec.get("kind", "state_machine") == "state_machine"
              for v in _flatten(vec)]
PERMIT_VECTORS = [v for _, vec in VECTORS if vec.get("kind") in ("permit_base",)
                  for v in _flatten(vec)]


@pytest.mark.parametrize("vec", SM_VECTORS, ids=[v["id"] for v in SM_VECTORS])
def test_c_state_machine_matches_vector(sm_driver, vec):
    errs, _, _ = run_sm_vector_c(sm_driver, vec)
    assert not errs, "\n".join(errs)


def test_c_transition_table_coverage(sm_driver):
    fired, visited = set(), 0
    for vec in SM_VECTORS:
        _, f, v = run_sm_vector_c(sm_driver, vec)
        fired |= f
        visited |= v
    rows = [r["id"] for r in SPEC["transitions"]]
    missing = [r for r in rows if r not in fired]
    report = {"rows": len(rows), "fired": len(rows) - len(missing), "missing": missing,
              "states_visited_mask": visited}
    out = os.environ.get("OAMR_SAFETY_COVERAGE_OUT")
    if out:
        pathlib.Path(out).write_text(json.dumps(report, indent=2) + "\n")
    assert not missing, f"rows never fired by the C code: {missing}"
    assert visited == (1 << len(SPEC["states"])) - 1


POSES = ["UNKNOWN", "STOWED", "CARRY", "OTHER"]
SRC = {"left": 0, "right": 1, "arms": 2}


def _us(seconds):
    return int(round(float(seconds) * 1e6))


def _pose(x):
    return POSES.index(x) if x in POSES else 0


def _permit_lines(vec):
    """Tokenise a permit_base vector for permit_vector_driver.c (sessions mapped to integers,
    defaults as in BasePermitModel)."""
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


@pytest.mark.parametrize("vec", PERMIT_VECTORS, ids=[v["id"] for v in PERMIT_VECTORS])
def test_c_base_permit_matches_vector(permit_driver, vec):
    lines, plan = _permit_lines(vec)
    proc = subprocess.run([str(permit_driver)], input="\n".join(lines) + "\n", capture_output=True,
                          text=True)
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
