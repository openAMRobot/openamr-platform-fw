# SPDX-License-Identifier: MIT
"""The checks of the velocity-frame row of the bus-load test (independent firmware audit, 19 Dec round-4 spot-check, "Bus-load test precision"): the 95 to 105 frames of two firmware
seconds are asserted on the DIRECT log of the master, not on received minus SDO counts; the steady-state row has no SDO write (or the write is part of the load); and the gaps are
checked across the EDGES of the window as well, the first and the last frame against the window boundaries, because adjacent in-window gaps do not cover a gap that spans an edge."""
import unittest

import busload_check as b

MS = 1000
WINDOW = (5_000_000, 7_000_000)  # two virtual seconds, scale 1


def frames(start, n, period_ms, scale=1.0):
    return [int(start + k * period_ms * MS * scale) for k in range(n)]


def good(scale=1.0):
    window = (5_000_000, 5_000_000 + int(2_000_000 * scale))
    return window, frames(window[0] + int(10 * MS * scale), 100, 20, scale)


class VelocityFrames(unittest.TestCase):
    def check(self, stamps, window=WINDOW, scale=1.0, writes=0):
        return b.check_velocity_frames(stamps, window[0], window[1], scale, 40.0, writes)

    def test_a_regular_log_passes(self):
        window, stamps = good()
        self.assertEqual(self.check(stamps, window), [])

    def test_the_count_is_the_direct_count_of_the_log(self):
        window, stamps = good()
        self.assertEqual(self.check(stamps[:95], window[:1] + (stamps[94] + 10 * MS,)), [])
        self.assertTrue(self.check(stamps[:94], window[:1] + (stamps[93] + 10 * MS,)))  # 94 frames: below 95
        extra = stamps + frames(stamps[-1] + 20 * MS, 6, 20)
        self.assertTrue(self.check(extra, (window[0], extra[-1] + 10 * MS)))  # 106 frames: above 105

    def test_a_log_with_fewer_than_ninety_frames_is_refused_whatever_the_count_elsewhere(self):
        window, stamps = good()
        self.assertTrue(any("90" in p for p in self.check(stamps[:80], window[:1] + (stamps[79] + 10 * MS,))))

    def test_a_gap_that_spans_the_start_of_the_window_is_found(self):
        window, stamps = good()
        late = stamps[4:]  # the first frame is 90 ms after the start of the window: 96 frames, every adjacent gap 20 ms
        problems = self.check(late, window)
        self.assertTrue(any("start" in p for p in problems), problems)

    def test_a_gap_that_spans_the_end_of_the_window_is_found(self):
        window, stamps = good()
        early = stamps[:-4]
        problems = self.check(early, (window[0], window[1]))
        self.assertTrue(any("end" in p for p in problems), problems)

    def test_the_edges_are_tolerated_up_to_the_deadline(self):
        window, stamps = good()
        self.assertEqual(self.check(stamps, (stamps[0] - 40 * MS, stamps[-1] + 40 * MS)), [])
        self.assertTrue(self.check(stamps, (stamps[0] - 41 * MS, stamps[-1] + 10 * MS)))

    def test_an_adjacent_gap_over_the_deadline_is_found(self):
        window, stamps = good()
        self.assertEqual(self.check(stamps[:50] + stamps[51:], window), [])  # one frame missing: 40 ms, the deadline
        self.assertTrue(self.check(stamps[:50] + stamps[52:], window))       # two missing: 60 ms

    def test_an_sdo_write_in_the_steady_state_row_is_refused(self):
        window, stamps = good()
        self.assertTrue(any("write" in p for p in self.check(stamps, window, writes=1)))

    def test_a_frame_outside_the_window_is_refused(self):
        window, stamps = good()
        self.assertTrue(self.check(stamps + [window[1] + 5 * MS], window))

    def test_the_gaps_and_the_edges_are_in_firmware_time_on_the_25_mhz_image(self):
        window, stamps = good(1.024)
        self.assertEqual(self.check(stamps, window, scale=1.024), [])
        late = stamps[4:]
        self.assertTrue(self.check(late, window, scale=1.024))

    def test_an_empty_log_is_refused(self):
        self.assertTrue(self.check([], WINDOW))


class Reconciliation(unittest.TestCase):
    def test_the_monitor_count_is_the_sum_of_the_kinds_with_the_direct_velocity_count(self):
        self.assertEqual(b.reconcile(n_all=100 * 2 + 97 + 30 + 20 + 4, reads=100, rpdo=97, tpdo=30, heartbeats=20, writes=2), [])
        self.assertTrue(b.reconcile(n_all=100 * 2 + 97 + 30 + 20 + 4, reads=100, rpdo=96, tpdo=30, heartbeats=20, writes=2))


if __name__ == "__main__":
    unittest.main()
