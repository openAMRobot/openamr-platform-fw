# Base controller time base

The H723 extends the 32-bit HAL millisecond tick to one boot-relative clock.
The extension reads and updates its state in a short interrupt-masked section
and is called from foreground, PendSV and CAN IRQ context. Unsigned subtraction
handles rollover. The clock must be sampled at least once per full HAL tick
cycle (about 49.7 days). Capture precision is 1 ms. CAN RX records the clock
when the adapter copies a frame from the hardware FIFO. FIFO order resolves
frames read in the same tick. TF-Luna records the time when the DMA parser
consumes the measurement. Ultrasonic ages use TIM13 and are converted to the
board clock when building the snapshot. None of these stamps measures the
physical event at the sensor or the wire.

Control intervals, freshness, command expiry, and feedback use boot-relative
time. Invalid position feedback clears odometry validity. The first new
position pair after loss or restart establishes the reference while retaining
the integrated pose. The odometry snapshot carries that pair's capture stamp.

The micro-ROS foreground synchronizes through the pinned
`rmw_uros_sync_session()` after creating a session and after each successful
periodic session ping. The measured agent epoch maps the same local clock used
for capturing samples. Losing the session or failing synchronization
invalidates that mapping. No stamped topics are sent before synchronization.
After synchronization, a capture before the first valid anchor of that
session is withheld. A repeated capture does not get a fresh header on
publication. An agent epoch step changes future ROS stamps and leaves control
ages and capture ordering intact. The status payload retains its independent
boot-relative `monotonic_us` field. An unavailable range may publish NaN at
report time after synchronization to indicate unknown coverage.

The board's transport and epoch synchronization execute in foreground. The
50 Hz drive service can preempt them. The rollover test exercises production
FDCAN capture with the HAL mock. Portable tests exercise pre-sync, stale,
future, duplicate, reconnect, and backward epoch steps. Live agent clock
steps and serial deadline measurements require independent QA.

The preliminary Option B integration preserves the Option B core's clock.
Shared board glue translates Option B's capture and command timestamps
using the board time sampled immediately before its drive initialization.
For Option B the translation is at HAL tick resolution and may differ by
one tick if initialization crosses a tick before it records its origin.
Option A, the SPI4 IMU, CAN capture and ROS platform time use the shared
board clock directly.
