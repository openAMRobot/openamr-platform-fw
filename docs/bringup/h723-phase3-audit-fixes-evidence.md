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

## H8, high: the 17-word ArmStatus snapshot was not atomic for an asynchronous producer

**Finding** (independent firmware audit, 18 Dec, finding H8): the reader copied the words when the counter was unchanged and the producer wrote the counter last; a producer that was writing the next payload did not change the counter at the beginning, so a reader could copy a mixed payload under a stable counter. The two barriers ordered accesses but did not publish an in-progress state, and the permit core checks the sequence and session of each arm, not the coherence of all the fields.
At the time of the audit the producer was a placeholder (a debugger or a test), not an asynchronous ROS subscriber; the fix is for the moment before one is connected.

**Fix** (`firmware/lift_link/include/oamr/lift_permit.h`, `src/lift_permit.c`, `board_lift.c`, `OamrArmFeeder.cs`): an odd / even generation on both sides (protocol in section 5 of the design document): `oamr_arm_status_publish()` (generation odd, 16 payload words, generation even, with fences) and `oamr_arm_status_read()`
(copy between two reads of the same even generation, otherwise retry and then give up); the board reads through it; the permit core ignores an odd generation; a failed read leaves the evidence to age out and is counted (`arm_unstable_reads`). The words are reached through load / store functions so that the tests can pause a writer.
The Renode feeder follows the same protocol and has two commands that model an independent bus master that stops in the middle of a message (`arms Tear n`, `arms Complete`).

**Regression tests:** host (`tests/host/safety/test_arm_status.c`, new): a writer paused at **every** word boundary (before the first store, after each of the 17 stores that make a message, after the last): the reader returns the old complete message before the first store, nothing at any point in between (the generation is odd), and the new complete message after the last;
a writer that runs during the copy (one store every n loads for n = 1 to 40, from every starting point: 760 cases): whatever the reader accepts is the old or the new message, whole, with its own generation, and both outcomes (accepted, refused) occur in the sweep; retries and give-up; the producer's order of stores.
`test_lift_permit.c`: an odd generation never refreshes the evidence and the next even one is accepted whole. Mutation check: with the parity and stability checks of the reader disabled, 3 of the 4 tests of `test_arm_status.c` fail (more than a thousand checks), and pass with them.
Renode (`oamr_lift_permit.robot`, "A Writer Paused Between Words Does Not Refresh The Evidence"): the feeder pauses a message after six words, with the new left pose CARRY among them: no message is counted, the permit is withdrawn as ARM_STATUS_STALE, the unstable reads are counted; when the writer goes on the whole message is accepted (ARM_POSE_UNSAFE), and STOWED messages after it bring the permit back.
