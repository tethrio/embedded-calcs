# embedded-calcs

A small C99 library and command-line tool for numbers that come up in embedded connectivity work:
Modbus RTU frames and timing, LoRa time on air and link budget, RS-485 bias and termination, CoAP
retransmission timing, and Bluetooth LE throughput.

The same formulas run the free browser tools at [tethrio.com/tools](https://tethrio.com/tools/).
The C tests compare 800 generated input cases against the tools' JavaScript (Modbus RTU timing,
LoRa airtime, link budget, RS-485 bias and cable, CoAP timing and BLE throughput), plus hand-checked
reference values and edge cases, so the website and this library agree on those functions.

## What it covers

| Area | Functions | Based on |
|---|---|---|
| Modbus RTU | `ecalc_crc16_modbus`, `ecalc_modbus_request` (functions 1 to 6), `ecalc_modbus_crc_ok`, `ecalc_rtu_timing` | Modbus over serial line guide: CRC-16/MODBUS, t1.5 and t3.5, fixed 750 us and 1,750 us above 19,200 baud |
| LoRa | `ecalc_lora_airtime`, `ecalc_link_budget` | The time-on-air formula from the Semtech SX127x datasheet, with automatic low data rate optimisation above 16 ms per symbol; SF6 only in implicit header mode. SX126x short-SF timing differs and is not modelled. Free-space path loss |
| RS-485 | `ecalc_rs485_bias`, `ecalc_rs485_cable` | Idle bus voltage with one bias network, terminators (DC or capacitor-coupled) and unit loads (differential loading only); the conservative length times bit rate rule of thumb (< 10^7, TI SLLA272) and propagation delay |
| CoAP | `ecalc_coap_timing` | RFC 7252 section 4.8.2: send windows, MAX_TRANSMIT_SPAN, MAX_TRANSMIT_WAIT, EXCHANGE_LIFETIME, NON_LIFETIME, and a check for sleepy end device poll periods |
| Bluetooth LE | `ecalc_ble_packet_us`, `ecalc_ble_throughput` | Packet airtime on 1M, 2M and Coded PHYs, notifications per connection event with L2CAP fragmentation, optional encryption and a packets-per-event cap |

The library has no dynamic allocation and no I/O. It uses `double` and `libm`, and compiles for a
Cortex-M4F at about 4.2 KiB of object text with `-Os`.

## Build and test

```sh
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

CI builds the tests with AddressSanitizer and UBSan, and compiles the library with `arm-none-eabi-gcc`
for a Cortex-M4F.

## Command-line examples

```console
$ ./build/ecalc modbus 1 3 0 10
01 03 00 00 00 0A C5 CD

$ ./build/ecalc rtu 9600
char 1145.8 us, t1.5 1719 us, t3.5 4011 us

$ ./build/ecalc lora 12 125 24
symbol 32.768 ms, preamble 401.41 ms, 33 payload symbols, total 1482.75 ms

$ ./build/ecalc coap 2000 1.5 4 | tail -1
MAX_TRANSMIT_SPAN 45000 ms, MAX_TRANSMIT_WAIT 93000 ms, EXCHANGE_LIFETIME 247000 ms

$ ./build/ecalc rs485 5 680 680 120 2 32
idle load 55.6 ohm, idle A-B 0.196 V (below 200 mV), driver load 53.4 ohm (below 54 ohm), bias 17.7 mW

$ ./build/ecalc ble 2M 15 251 247
10 notifications (10 packets) per event, 2440 app bytes, 1301.3 kbit/s
```

## Limits

These are planning figures. The BLE result is a ceiling under a simple model: one direction, an
empty packet back for every data packet, 150 us between packets including after the last response,
and all fragments of a notification in one connection event. Real stacks lose time to controller
scheduling. For CoAP, NON_LIFETIME assumes the default latency; with a custom latency shorter than
the ACK timeout, keep message IDs for the longer of the two. The LoRa sensitivity and RS-485 unit-load
models are typical values; check your radio and transceiver datasheets. The RS-485 model assumes one
bias network and ignores receiver hysteresis and ground offset.

## Licence

MIT. Maintained by [Tethrio Technologies](https://tethrio.com), an embedded firmware studio.
Questions or corrections: open an issue, or write to connect@tethrio.com.

Follow Tethrio on [LinkedIn](https://www.linkedin.com/company/145337401/).
