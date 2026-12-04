# CTL-017 auxiliary requests on the H723

The pinned peer is openamr-upperbody-fw #21 at
`7a0434b9619029442aa8e81997f2f0a5cef5ef3d`. The named FW6 follow-up branch
was absent at integration. The peer object dictionary specifies node
`0x10`, RPDO2 `0x310` with three bytes (light on, duty 0–100 percent, Getac
enable), and TPDO2 `0x290`, byte 7 bits 1 and 2, for the two logical outputs.
[CTL-017 object dictionary, sections 4–5](https://github.com/openAMRobot/openamr-upperbody-fw/blob/7a0434b9619029442aa8e81997f2f0a5cef5ef3d/docs/ctl017_object_dictionary.md)

`app_base_io_request_aux()` accepts one request from a trusted foreground
caller while FDCAN3 is healthy and the node's operational heartbeat is
fresh. No caller sends a default request. The authorized host command
interface and its authentication and ownership remain open with Evans.
The local request expires after 100 ms if admission is blocked. On an
adapter fault, loss of the operational heartbeat, or host-session loss,
the pending request is discarded and the board requests cancellation of
any pending slot it owns. A new request is required after reconnect.

`app_base_io_aux_report()` exposes the explicit request, HAL admission
time, and independently observed logical flags. A newer matching TPDO2
within 300 ms records a logical match. TPDO2 carries no request ID or duty
echo. It cannot confirm which request caused the output, the PWM duty, or
physical Getac power-good. Base auxiliary status reports the light flag
while fresh. Its duty field remains the schema placeholder and Getac
power-good remains UNKNOWN. A late TPDO2 can refresh observed output
state without confirming an expired request. HAL completion and abort
counters are separate from logical reporting. Cancellation can lose the
race with a frame already transmitting, so hardware timing and delivery
remain independent QA checks.

This path only submits RPDO2. RPDO1, homing, lift permits and commissioning
remain outside the auxiliary API.
