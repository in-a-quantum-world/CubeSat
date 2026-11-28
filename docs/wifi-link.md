# Laptop ↔ ESP32-S3 WiFi link

Companion to `protocol-spec.md` (covers SPI link)

## Setup
- The ESP32-S3 runs its own WiFi access point; the laptop joins it. No router.
- (PROPOSED) ESP32-S3 address 192.168.4.1. Requests on UDP port 4210, telemetry on port 4211.

## (PROPOSED) Transport: UDP for both kinds of traffic

| Traffic | Direction | Rule | Why |
|---|---|---|---|
| Telemetry | Cube → laptop | Streamed, never resent | Newer data matters more; a lost packet is useless by the time it could be resent. TCP would hold newer packets back until the old one arrived |
| Commands (SET_ATTITUDE, STATUS heartbeat) | Laptop → cube | ACK, resend after 50 ms, up to 3 tries | Commands must arrive; UDP doesn't resend by itself. Same pattern as the SPI link (spec §6) |

## (PROPOSED) Numbers

| Item | Value | Reason |
|---|---|---|
| Command ACK timeout | 50 ms | Covers WiFi there and back plus a full 15 ms SPI retry burst, with room for small WiFi spikes |
| Command tries | 3 (150 ms total) | Well inside the 1 s link-loss timeout and shorter than the 200 ms heartbeat gap |
| Telemetry rate | 100 Hz | Matches the SPI poll rate (spec §7) |
| Telemetry data rate | 49 B × 100 = 4.9 kB/s | 21 B GET_ATTITUDE frame + 28 B UDP/IP headers; tiny for WiFi |

## (PROPOSED) Packet format
Each UDP packet carries exactly one frame in the spec §3 format (A5, command, length, payload, CRC). One codec for everything: less code and fewer bugs. The ESP32-S3 checks each frame and rejects bad ones before they reach the STM32.

## To test later
Round-trip time and loss over 1000 requests at 1 m and across the room; what happens when the laptop walks out of range.