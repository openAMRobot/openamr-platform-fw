# micro-ROS link load: an estimate for 115200 and 921600 baud

**An estimate, not a measurement.** The real measurement comes with the micro-ROS client in step 2.4. The plan: 115200 baud for bring-up, 921600 once the link is stable; the baud
is a build setting (CMake cache variable `OAMR_MICROROS_UART_BAUD`, presets `Release-Robot` and `Release-Robot-921600`).

## What a message costs on the wire

micro-ROS over a serial transport uses the XRCE-DDS stream framing: begin flag 0x7E, source address, destination address, 16-bit length, the payload, a CRC-16, with the
octets 0x7E and 0x7D escaped by 0x7D and an exclusive-or with 0x20 (eProsima Micro-XRCE-DDS-Client, `src/c/profile/transport/stream_framing/stream_framing_protocol.c`,
functions `uxr_write_framed_msg` and `uxr_add_next_octet`). Framing is therefore **7 octets** per frame plus the escapes: for uniformly random payload octets each byte is escaped with
probability 2/256, an expected growth of **0.78 %** (a payload full of 0x7E or 0x7D would double, which a CDR-serialised message does not do).
Inside the frame: the XRCE message header (4 octets, 8 with a client key: the **8** is used here as the larger case), one submessage header (**4** octets, `SUBHEADER_SIZE` in
`src/c/core/session/submessage_internal.h`), the WRITE_DATA request (request id 2 + object id 2 = **4** octets) and the CDR-serialised sample (4 octets of encapsulation header
included in the payload figures below); submessages are padded to 4 octets (`uxr_submessage_padding`). The header sizes are those of the OMG DDS-XRCE specification (DDS-XRCE
1.0) as implemented by that library; they are an assumption of this estimate to be checked on the wire in step 2.4. Reliable streams add HEARTBEAT and ACKNACK submessages
(period and size not measured here: **not included**, TODO in step 2.4).

Wire octets per message = (7 + pad4(8 + 4 + 4 + P)) x 1.0078, P = the serialised sample.
UART 8N1 is 10 bit times per octet: **11 520 octets/s at 115200 baud, 92 160 octets/s at 921600 baud**, each direction (full duplex).

## The planned traffic

| Topic | Direction | Rate | P (octets) | wire octets per message | octets/s | % of 115200 | % of 921600 |
|---|---|---|---|---|---|---|---|
| /base/status | MCU to host | 10 Hz | 64 | 88 | 877 | 7.6 % | 1.0 % |
| /base/aux_status | MCU to host | 5 Hz | 32 | 55 | 277 | 2.4 % | 0.3 % |
| odometry | MCU to host | 50 Hz | 730 | 761 | 38045 | 330.3 % | 41.3 % |
| /cmd_vel | host to MCU | 20 Hz | 52 | 76 | 1512 | 13.1 % | 1.6 % |
| **total MCU to host** | | | | | **39199** | **340.3 %** | **42.5 %** |
| **total host to MCU** | | | | | **1512** | **13.1 %** | **1.6 %** |

Sources and assumptions of the table:

- **Rates.** `/base/status` 10 Hz and `/base/aux_status` 5 Hz are the planned rates (owner, 17 Dec). Odometry 50 Hz is the control-loop rate (docs/architecture/control-loop.md: the 50 Hz
  loop publishes the wheel odometry); the real publish rate is TODO(Evans). `/cmd_vel` at 20 Hz is the expected rate of a Nav2 controller (the Nav2 controller server default,
  `controller_frequency` 20 Hz, https://docs.nav2.org/); the real rate is TODO(Evans).
- **P of the standard messages, computed from the .msg definitions** (CDR, little endian, 4-octet encapsulation header, float64 aligned to 8): `geometry_msgs/Twist` = 4 + 6 x 8 = **52**;
  `nav_msgs/Odometry` = 4 + header stamp 8 + frame_id string (4 + 5 for "odom") + child_frame_id string (4 + 10 for "base_link") + pose (3 + 4 float64 = 56) + pose covariance (36 x 8 = 288)
  + twist (6 x 8 = 48) + twist covariance (288), with alignment padding, about **730**. The frame names "odom" and "base_link" are the usual ROS names and an assumption (TODO(Evans)); other names change P by a few octets.
- **`/base/status` and `/base/aux_status` have no message definition in this repository yet**: P = 64 and 32 octets are **assumptions** (TODO(Evans): the definitions). Each 100 octets of P
  add about 1240 octets/s at 10 Hz.
- The escape growth is an expectation, not a bound; reliable-stream traffic is not included; the host-to-MCU direction is far below its capacity in every case.

## What it means

- **115200 baud cannot carry odometry at 50 Hz**: one odometry message is **761 octets** on the wire, which takes **66 ms** at 115200 baud and 8.3 ms at 921600; the load of the three outgoing topics is 39199 octets/s,
  340 % of the line at 115200. With the other two topics (1154 octets/s) the odometry rate that fits in 70 % of the line is about **9.1 Hz** at 115200 and **83 Hz** at 921600.
  115200 is a bring-up rate (a few topics, or odometry at about 10 Hz); **921600 is needed for the planned set** (43 % of the line at 921600 for the whole outgoing set).
- **The polled transmit of the transport is bounded to 8 ms per call** (`OAMR_TRANSPORT_WRITE_TIMEOUT_MS`, `board_transport.c`, a fifth of the 45 ms stall budget): 8 ms is 92 octets at 115200 and 737
  octets at 921600, **less than one odometry message (761 octets)** at either rate. Step 2.4 has to send from a transmit ring with the transmit interrupt (or the loop sends in pieces, not
  holding the loop for more than the bound); the polled path is a bring-up convenience. This is a finding of the estimate for step 2.4, not a change made now.
- **The receive ring (1024 octets) holds the host-to-MCU stream only** (`/cmd_vel` and the acknowledgements, about 1512 octets/s): 1024 octets are 0.68 s of that traffic, and 11 ms of a *full* 921600 line, so the ring is
  sized by the traffic, not by the line rate; TODO(Evans) / step 2.4: size it from the real inbound message set.

Reproduce the numbers: the formula above; every figure in the table is wire(P) x rate.
