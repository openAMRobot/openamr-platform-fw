# H723 SPI4 IMU and USART3 lab telemetry

The ICM-42688-P polling profile uses 100 Hz output data rate, ±16 g and
±2000 degrees/s. It checks WHO_AM_I `0x47` and reads back the configuration
before accepting samples. The foreground checks data-ready every 5 ms
when service permits and takes the poll timestamp. An ambiguous ready flag,
failed transfer, invalid raw code, or sample older than 100 ms cannot
produce an IMU message. A chip which did not initialize is retried once
per second. The detected state and age feed the IMU subsystem on base
status. The control service and drive rate remain independent.
[TDK DS-000347 rev 1.6, pp. 35–36, 69, 76–78, 88](https://product.tdk.com/system/files/dam/doc/product/sensor/mortion-inertial/imu/data_sheet/ds-000347-icm-42688-p-v1.6.pdf)

The default 115200 baud 8N1 link has 11,520 B/s in each direction and an
8,064 B/s steady data target after reserving 30%. The following periods
apply to the USART3 lab images of A and integrated B. ROS delivery evidence
and the higher-rate I8 deployment profile require independent QA.

| Stream | Lab rate | Measured CDR bytes |
| --- | ---: | ---: |
| Base status, 16 faults and 16 subsystems | 4 Hz | 476 A, 484 B |
| Auxiliary status | 2 Hz | 96 |
| Odometry, valid | 1 Hz | 720 |
| Raw IMU, valid | 1 Hz | 320 |
| Two ToF ranges | 1 Hz each | 48 each |
| Four sonar ranges | 1 Hz each | 60, 64, 60, 60 |
| B left, right and PWM debug | 1 Hz each | 24 each |
| Magnetometer | 0 transmitted | No sensor data |
| Incoming Twist model | 50 Hz | 48 |

The fixture uses the pinned generated Micro-CDR serializers, real message
builders, and pinned XRCE framing encoder for an illustrative DATA packet.
It charges 12 bytes for XRCE session/submessage/object framing. It also
computes a worst-case bound in which each address, length, payload and CRC
byte is escaped. At the listed rates, modeled data TX is **3,743 B/s A**
and **3,907 B/s B**. Worst-case escaped data is **7,470 B/s A** and
**7,789 B/s B**. Modeled RX is **3,350 B/s**, with a **6,650 B/s** worst
case. The bounds leave 594 B/s A and 275 B/s B within the TX target for
steady protocol traffic beyond those DATA frames. Actual ACK/NACK, sync,
retransmit, reconnect and lab tuning traffic were not measured on a live
agent. Frames are smaller than the pinned 1024-byte transport MTU.

Coincident publications can require up to 4,274 wire bytes A and 4,545 B
under the full-escape bound. A foreground serial write can span multiple
control ticks. Sensor topics use latest-sample telemetry and can drop
intermediate samples. Late samples, invalid data and failed publications
are not replayed. Reliable status retries are handled by XRCE. The 50 Hz
control tick remains independent of ROS publishing.

To reproduce the framing fixture with the pinned host archive, run from
the repository root. Set `lib` to the absolute output path of
`tools/uros/build_libmicroros.sh <archive-dir> host`.

```bash
includes=()
for dir in "$lib"/include "$lib"/include/* firmware/*/include; do
  [[ ! -d "$dir" ]] || includes+=("-I$dir")
done
cc -std=gnu11 -O2 -ffunction-sections -fdata-sections -Wl,--gc-sections \
  "${includes[@]}" \
  -I"$lib/mcu_ws/src/eProsima/Micro-XRCE-DDS-Client/src/c/profile/transport/stream_framing" \
  tools/uros/measure_h723_serial.c "$lib/libmicroros.a" -lm -o /tmp/oamr-serial-measure
/tmp/oamr-serial-measure A
/tmp/oamr-serial-measure B
```
