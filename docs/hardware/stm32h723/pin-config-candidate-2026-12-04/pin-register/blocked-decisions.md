# Remaining decisions and boundaries

This candidate defines the development direction without inventing final GPIO assignments or authorizing powered operation.

## 1. RESET architecture — direction defined; physical GPIO still unassigned

The preserved electrical notes support this separation:

- **LANBOO NO1:** drives the second Finder relay KR.
- **KR contacts:** handle the hardwired sequence: **11–14 NO-A, 21–24 NO-B, 31–32 NC release**, subject to Evans’s circuit approval.
- **LANBOO NO2:** an electrically independent contact reserved for an H723 **timing/diagnostic input only**.

The MCU interface must be a **3.3 V logic-domain dry-contact interface**, with a defined pull, series protection and explicit open/short/high-impedance behavior. Battery, F-SAFE or KR-coil voltage must not reach the H723 GPIO.

The input observes RESET intent; it is not a replacement for the hardwired RESET/E-stop path and must not automatically authorize a restart. The exact timing/recovery policy remains human-owned. Do not mix older NC-based RESET documentation with this independent-NO2 architecture without a documented reconciliation.

**Still unassigned:** the actual MCU GPIO, EXTI mapping and connector route. Complete the current IOC/free-pin/NUCLEO review before releasing them. Physical contact wiring and conditioning also remain to be verified.

## 2. IMU INT1 — optional for initial Option A integration

The current driver’s polling path reads `INT_STATUS` and, when data is ready, reads the sample. INT1 therefore does **not** need to block initial IMU development or Option A.

Keep:

- **PE11:** candidate software chip-select, initially high/deselected.
- **PE12/PE13/PE14:** SPI4 SCK/MISO/MOSI.

The interrupt configuration is pulsed, push-pull, active-high. That selected output mode does not establish the physical INT1 GPIO or its connector. The old PG6/PE7 suggestions remain unassigned and must not be treated as released pins.

Proceed with polling and WHO_AM_I/configuration read-back, then add INT1 only after its pin/EXTI/connector review. The current application still reports the IMU absent until the SPI adapter is integrated; no `/imu/mag` data is invented.

## 3. CAN allocation — accepted for development

**Four TX FIFO elements on FDCAN1 and FDCAN3 are accepted for development** as a provisional resource allocation. This is not proof of timing, physical delivery, final queue sizing or safe recovery behavior.

The source checker confirms non-overlap only. TX completion, abort, timeout, bus-health behavior and the final allocation still need implementation and tests.

Also outstanding:

- ZLAC V4.2 object map and `2000h`, `1017h`, X0, `6041h`, and `2026h` rulings.
- Actual CANopen NMT/commissioning/SDO write/read-back implementation and production command path.
- CAN TX completion/abort/timeout and bus-health integration.
- CAN3 auxiliary-request path, with no lift motion implied.
- Production Ethernet/micro-ROS UDP transport; current candidate lab transport is USART3 at 115200.
- USART3 diagnostics/micro-ROS ownership and reconnect behavior.

## 4. Human-owned boundaries remain separate

This package does not authorize:

- RESET/E-stop/K1/K2/Kpre changes.
- Motor/lift-enable or braking behavior.
- Watchdog policy or automatic restart after stop/fault.
- Any powered actuator test or physical motion.

Normal CAN TX, CANopen configuration/read-back, PDO commands, heartbeat, feedback, odometry, and diagnostics remain required engineering work; the human safety boundary is not a reason to omit them.

## 5. Hardware and ultrasonic choices to reconcile later

The reviewed source still names/parses MB7060 ultrasonic hardware, while the selected hardware is MB1240 / XL-MaxSonar-EZ4. This package does not rename that implementation or declare compatibility. It also does not resolve the Option B ZBLD supply/regeneration and stopping hold points.

## 6. Physical approval/measurement still required

- Confirm actual transceiver and connector wiring for CAN1/CAN3.
- Measure PE11 deselected state and the eventual INT1 behavior.
- Measure RESET/high-impedance states and any approved output conditioning.
- Record board revision, image SHA, exact pin map and measured results before any separately authorized powered test.
