# Not verified / blocked

This candidate package was produced without physical hardware access.

## Not performed

- No CubeMX GUI open/regeneration or GUI pinout export.
- No H723 flashing, boot, reset, high-impedance, or output-level measurement.
- No real CAN frame transmitted to or received from a ZLAC8015D or CTL-017.
- No TX completion, abort, timeout, bus-off, or transceiver acceptance test.
- No production CANopen NMT, commissioning, SDO download/read-back, or enabled wheel command.
- No micro-ROS-enabled H723 image, `/cmd_vel` session, odometry topic session, QoS check, or reconnect test.
- No physical ICM-42688-P WHO_AM_I, CS, INT1, or data-ready measurement.
- No RESET electrical source or role verification.
- No actuator enable, powered motion, braking, stopping, regeneration, or safety acceptance.
- No Option B ZBLD/AS5040 interface acceptance.

## Provisional assignments

- **RESET direction:** isolated LANBOO NO2 for H723 timing/diagnostic only; NO1/KR handles the hardwired sequence. Exact MCU GPIO, EXTI, connector and 3.3 V conditioning remain provisional. No restart is authorized by this input.
- **IMU_INT1:** optional for initial SPI polling; exact pin/EXTI/connector remains unassigned. The current application has not yet integrated the SPI adapter, so physical IMU acquisition is still unverified.
- **Option B encoder candidates:** TIM3 PB4/PB5 and TIM23 PF0/PF1 remain unapproved references only.
- **PE11 IMU_CS:** candidate only, high in IOC; actual connection and deselected behavior are not measured.

## Other unresolved engineering

- Proposed four-TX FIFO capacity is not a demonstrated delivery or latency guarantee.
- ZLAC V4.2 object and brake-interface rulings remain open.
- Production Ethernet/micro-ROS UDP is unimplemented; lab USART3 is the only current board transport candidate.
- USART3 diagnostics ownership, UART close/reopen/error lifecycle, and micro-ROS initialization failures require correction.
- Odometry validity after feedback loss/rebase and timestamp semantics require correction.
- MB7060 naming/parsing in the existing sensor groundwork must be reconciled technically with selected MB1240 hardware, not merely renamed.
- Option B supply/regeneration and stopping hold points remain open.

SKIP or BLOCKED is not PASS. Host tests, static checks, source-derived diagrams, and successful builds are not hardware acceptance.
