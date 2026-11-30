# Compatibility

This page records existing hardware evidence, not a completed v1 release sign-off. Compile success does not establish physical bus compatibility. See [Validation](VALIDATION.md) for test criteria.

## Current status

The primary runtime targets are the original **ESP32** and **ESP32-S3**, both using ESP-IDF. Core climate, fan, vane, 3D Auto, command-confirmation, worker, diagnostics, and transport work is implemented and hardware-tested on the available units.

- `fast_gpio_rx` with `fast_gpio_tx` remains the conservative compatibility baseline and the internal recovery path for hardware-assisted transports. Hardware validation on both ESP32 and ESP32-S3 showed clean protocol RX and reliable semantic commands, with the known cost of roughly 200 ms-class synchronous RX loop occupancy.
- `external_clock_rx` with `fast_gpio_tx` is **experimental**. Testing on both ESP32 and ESP32-S3 showed intermittent checksum/synchronisation corruption. The no-worker path is more reliable for commands, but the RX integrity issue remains, so this backend is not currently release-validated.
- `rmt_spi_rx` with `fast_gpio_tx` is a validated hardware-assisted split path on ESP32-S3 and completed an approximately 47.5-hour soak with clean RX protocol health. Hardware comparison testing showed `command_worker: false` is strongly preferred because worker polling materially increases FastGPIO TX misses and command-confirmation failures.
- `rmt_cs_spi` is the preferred consolidated FIFO-backed full-duplex path for the original dual-core ESP32 and ESP32-S3. It owns RX and TX, derives an internal chip-select boundary from the SCK idle gap, and uses `SPI_DMA_DISABLED` because 20-byte and 33-byte MHI frames fit within the SPI slave FIFO transaction capacity. Both worker and no-worker configurations have passed short hardware validation.
- The original ESP32 `rmt_cs_spi` path applies a target-specific mode-3 receive-edge correction. ESP32-S3 uses the normal ESP-IDF mode-3 configuration.
- The command coordinator now confirms commands from returned MOSI state, suppresses duplicates, retries bounded failures, and supersedes stale horizontal/3D confirmation generations with the latest composite intent.
- Vertical vane, horizontal vane, and 3D Auto mapping completed an 80-case hardware matrix with all requested combinations confirmed.
- Four-speed and three-speed fan profiles are supported. Four-speed is the default and exposes Quiet as a distinct protocol state.
- Outdoor Unit Silent Mode is available as an opt-in switch using the discovered `0xDD` operation-data feedback and `0x21` command path. It is model-dependent and still requires wider hardware validation.
- ESP32-C3 has compile coverage through the legacy FastGPIO path, but runtime operation is not yet validated.

Hardware evidence is limited to the tested boards and air-conditioner models. Wider model compatibility, ESP32-C3 runtime operation and model-specific protocol fields remain open validation areas.

Implemented functionality includes 20-byte and 33-byte frames, climate control, configurable fan profiles, vertical and horizontal vanes, 3D Auto, command confirmation, duplicate suppression, latest-intent command coalescing, common status sensors, opdata sensors, room-temperature publication control, external temperature input, and detailed runtime diagnostics.

## Hardware driver guide

| ESP chip | Validated hardware | Recommended selection | Status | Notes |
|---|---|---|---|---|
| ESP32 | M5Stack Atom based on original ESP32 | `rmt_cs_spi` for preferred full-duplex operation; `fast_gpio_rx` as the compatibility fallback | **Validated** | `rmt_cs_spi` passed 33-byte RX/TX and command testing with and without the command worker. `external_clock_rx` remains experimental because intermittent RX corruption was reproduced on this target. |
| ESP32-S3 | Current ESP32-S3 test unit; M5Stack Atom S3 Lite | `rmt_cs_spi` for preferred full-duplex operation; `rmt_spi_rx` with `fast_gpio_tx` as the validated split alternative; `fast_gpio_rx` as compatibility fallback | **Validated** | `rmt_spi_rx` is clean with the worker disabled. `external_clock_rx` remains experimental because intermittent RX corruption was reproduced on this target. |
| ESP32-C3 | No runtime-validated board yet | `fast_gpio_rx` with `fast_gpio_tx` | **Compile-tested only** | Representative compile coverage exists, including 20-byte frames and the three-speed fan profile. Runtime behaviour is not validated. |

Add tested boards or modules to the matching chip row as results become available. Keep one consolidated row per ESP chip family rather than creating a row for every board.


See [the driver guide](drivers/README.md) for target-specific restrictions and configuration.
