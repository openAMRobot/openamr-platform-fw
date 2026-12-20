# SPDX-License-Identifier: MIT
"""The checks of the velocity-frame row of the bus-load test (tests/renode/robot/oamr_boot.robot, "The Bus Load Of The Whole Drive Path Is Counted").

Independent firmware audit, 19 Dec round-4 spot-check, "Bus-load test precision":
  - the 95 to 105 frames of two firmware seconds are asserted on the DIRECT log of the master (the frames of the model's own log), not on received minus SDO counts;
  - the steady-state row has no SDO write (a write is part of the load: the row asserts that there is none);
  - the gaps are checked across the EDGES of the window too: the first frame against the start of the window and the last frame against its end, because the adjacent in-window gaps do not
    cover a gap that spans an edge.
Times are virtual microseconds; scale is the virtual seconds per firmware second (1.024 on the 25 MHz image, 1 on every other); the deadline is in firmware milliseconds.
"""

COUNT_MIN = 95
COUNT_MAX = 105
LOGGED_MIN = 90


def check_velocity_frames(stamps_us, start_us, end_us, scale, deadline_ms, sdo_writes, count_range=(COUNT_MIN, COUNT_MAX), logged_min=LOGGED_MIN):
    """The problems of the velocity-frame log of one window ([] = none)."""
    problems = []
    n = len(stamps_us)
    if sdo_writes != 0:
        problems.append("%d SDO write(s) in the steady-state row: the load does not account for them" % sdo_writes)
    if n == 0:
        problems.append("no velocity frame in the log of the master")
        return problems
    lo, hi = count_range
    if not lo <= n <= hi:
        problems.append("%d velocity frames in the log of the master, the window allows %d to %d" % (n, lo, hi))
    if n < logged_min:
        problems.append("the log of the master holds only %d velocity frames, fewer than %d" % (n, logged_min))
    ordered = sorted(stamps_us)
    if ordered[0] < start_us or ordered[-1] > end_us:
        problems.append("a velocity frame lies outside the window [%d, %d] us" % (start_us, end_us))
    deadline_us = deadline_ms * 1000.0 * scale
    first_gap = (ordered[0] - start_us) / 1000.0 / scale
    last_gap = (end_us - ordered[-1]) / 1000.0 / scale
    if first_gap > deadline_ms:
        problems.append("the first velocity frame is %.3f firmware ms after the start of the window (deadline %s ms)" % (first_gap, deadline_ms))
    if last_gap > deadline_ms:
        problems.append("the last velocity frame is %.3f firmware ms before the end of the window (deadline %s ms)" % (last_gap, deadline_ms))
    worst = max(((b - a) for a, b in zip(ordered, ordered[1:])), default=0)
    if worst > deadline_us:
        problems.append("two velocity frames are %.3f firmware ms apart (deadline %s ms)" % (worst / 1000.0 / scale, deadline_ms))
    return problems


def reconcile(n_all, reads, rpdo, tpdo, heartbeats, writes):
    """The monitor's count of every frame must be the sum of the kinds (rpdo: the velocity frames as the model counted them, received minus SDO). A reconciliation of the counters among themselves; the assertions on the velocity frames are check_velocity_frames on the log."""
    expected = reads * 2 + rpdo + tpdo + heartbeats + writes * 2
    if n_all != expected:
        return ["the monitor counted %d frames, the kinds sum to %d" % (n_all, expected)]
    return []
