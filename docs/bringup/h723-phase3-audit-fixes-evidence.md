# H723 base controller, Phase 3 (lane H), fixes of the independent firmware audit of 18 Dec: evidence

**Lane H. Needs two human approvals, Evans and Alex. Nothing is powered with this.** Draft PR #99. One section per finding, each with its regression test. Results of CI are in the checks of the PR for the commit named in each section;
hardware results are recorded separately and there are none for these findings.

## H3, critical: a pending lift withdrawal could be encoded as a grant

**Finding** (independent firmware audit, 18 Dec, finding H3): a falling edge of the permit set a pending flag; a send that the CAN controller refused left it set; if the evidence recovered meanwhile the live flag was true again, and the retry encoded the live flag. The "withdraw" argument changed the accounting, not the payload: the receiver could miss the withdrawal entirely while the sender counted one as sent.

**Fix** (`firmware/lift_link/src/lift_link.c`, `lift_link.h`):
- the falling edge latches `deny_pending` and `deny_reason` (a reason 0 becomes UNKNOWN: 0 is only for a grant);
- while a deny is pending the poll sends **only** the deny: an earlier refused periodic grant cannot go out before or instead of it, and the live flag is not read for that frame;
- the deny frame is encoded as flag 0 with the latched reason, whatever the live flag is; `permit_withdraw_frames` is incremented only after the controller accepted a frame whose payload is a deny;
- the frame after it follows the live flag on the 50 ms grid (a recovered grant waits for the grid, as before); a denial in a periodic frame never carries reason 0 either.
"Accepted by the controller" means accepted into the TX FIFO. The firmware has no confirmation that the bus delivered the frame or that CTL-017 acted on it; the receiver's rules (the 200 ms stale rule, a new command after a withdrawal) are what the lift relies on.

**Regression tests** (`tests/host/safety/test_lift_link.c`, four new tests): the refused withdrawal with the evidence recovered before the retry (the first accepted frame after the refusal is the deny with the latched reason and the next sequence number, nothing for the rest of the grid, then the grant;
a grant is never counted as a withdrawal); a refused periodic grant followed by a one-pass withdrawal and recovery (no grant between the refusal and the deny); several withdrawals and recoveries while the bus refuses (one deny, with the reason of the latest withdrawal, first); a denial never carries reason 0.
Mutation check: with the old payload rule restored in `send_permit()` the first three tests fail (3 of 3 failed in this sandbox), and pass again with the fix. The Renode bus accepts every frame at once, so the interleaving is a host test; the existing Robot withdrawal tests still apply unchanged.
