# ESC BLE Bridge

Parameter-read and firmware-update for OMP OFS3 ESCs for the ESP32-C3 Super Mini. It exposes BLE service
`FFF0`, write characteristic `FFF2`, and notify characteristic `FFF1`. It
forwards CRC-valid reads and supported update commands, and fragments UART replies
into BLE notifications that fit the negotiated MTU.
Parameter writes remain outside the scope of this prototype.
Verify app discovery, connection, device information, and parameter reads on the
bench. Full firmware upgrades still need end-to-end bench validation.

## Build and flash

GitHub Actions builds the firmware with ESP-IDF 5.5.3 and uploads an
`esc-ble-bridge-esp32c3` artifact. Extract `esc-ble-bridge-merged.bin` and flash the
merged image at address `0x0` using Espressif's browser-based serial flasher
in Chrome or Edge. Connect the Super Mini over USB for the first test.

To build with ESP-IDF already installed, run
`idf.py set-target esp32c3` followed by
`idf.py build merge-bin -o esc-ble-bridge-merged.bin`.

## UART wiring

Verify both devices use compatible logic levels. Connect ground and cross the
signal directions. Disconnect the original bridge before driving the ESC input.
Power the Super Mini over USB for bench testing.

| Super Mini | ESC |
| --- | --- |
| GPIO4 TX | PB7 RX |
| GPIO5 RX | PB6 TX |
| GND | Signal ground |

UART is 115200 8N1. The UART pin assignments are configurable via menuconfig.
GPIO18 and GPIO19 are reserved for native USB.
