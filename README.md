# MHI-AC-Ctrl for ESPHome (ESP-IDF)

Control and monitor Mitsubishi Heavy Industries (MHI) air conditioners in Home Assistant using an ESP32, ESPHome and the indoor unit's wired communication interface.

This ESP-IDF external component builds on the community MHI-AC-Ctrl projects, with an emphasis on reliable bus communication, confirmed control, hardware-assisted SPI and actionable diagnostics.

> [!NOTE]
> Use a published release tag for stable installations. The `master` branch is the development source; check the [compatibility matrix](docs/COMPATIBILITY.md) and [release notes](CHANGELOG.md) for validation status.

## Features

- Native ESPHome climate entity for power, operating mode, target temperature and fan control.
- Vertical vanes, horizontal vanes and 3D Auto on compatible units; configurable three- and four-speed fan profiles.
- Outdoor temperature, compressor frequency, current, run time, error codes and other model-dependent operation data.
- Optional external room-temperature input, estimated power and session energy, and receive-only Active Mode control.
- Hardware-assisted full-duplex SPI on ESP32 and ESP32-S3, without a physical chip-select wire.
- Commands confirmed against returned AC state, with bounded retries and duplicate suppression rather than optimistic updates.
- Automatic FastGPIO recovery when the hardware-assisted primary transport fails; safe mode if neither transport is usable.
- Detailed transport, command and operation-data diagnostics, with automated host tests and ESP-IDF compile coverage.

## Supported hardware

| ESP chip | Recommended transport | Evidence |
|---|---|---|
| ESP32 (original dual-core) | `rmt_cs_spi` | Hardware-validated; months of real-world operation |
| ESP32-S3 | `rmt_cs_spi` | Hardware-validated; months of real-world operation |
| ESP32-C3 | `fast_gpio_rx` + `fast_gpio_tx` | Compile-tested only |

The ESP32 and ESP32-S3 reference installations use M5Stack Atom boards with Fokse adapter boards. Both have been running for months, as reported by the maintainer.

FastGPIO is the conservative alternative on ESP32 and ESP32-S3. The split `rmt_spi_rx` path is also hardware-tested on ESP32-S3 with the command worker disabled. The experimental `external_clock_rx` backend has known RX integrity problems and is not recommended for normal use.

Both 20-byte and 33-byte frame layouts are implemented. Horizontal vanes and 3D Auto require the extended 33-byte layout. Features such as Outdoor Unit Silent Mode are model-dependent. This is not a universal compatibility claim for every MHI model, board or connector.

See the [compatibility matrix](docs/COMPATIBILITY.md) for test evidence and limitations, and the [hardware installation guide](docs/INSTALLATION.md) before connecting anything to the AC.

## Getting started

1. Choose an ESP32 or ESP32-S3 board with a suitable MHI electrical interface or adapter. Verify the exact connector, power supply and signal levels. Never connect an unverified AC bus directly to an ESP GPIO.
2. Start from the [recommended hardware-assisted example](examples/rmt_cs_spi.yaml), or the [FastGPIO baseline](examples/simple.yaml) for conservative bring-up.
3. Set the board, secrets, GPIOs and frame size for your installation. Remove extended-feature entities if the unit uses 20-byte frames.
4. Validate and install the ESPHome configuration, add the device to Home Assistant, and verify valid frames and command confirmation before enabling automations.

The example configurations use ESPHome 2026.3.0 as their declared minimum and ESP-IDF as the framework. See [Validation](docs/VALIDATION.md) for the current compile gate.

### External component and climate configuration

Add these sections to an otherwise working ESPHome ESP-IDF configuration. This example uses the ESP32-S3 example pin mapping and a 33-byte unit; replace both as appropriate. It is not a complete device YAML.

```yaml
external_components:
  - source:
      type: git
      url: https://github.com/Astute4185/MHI-AC-Ctrl-ESPHome_ESP-IDF
      ref: master
    components: [MhiAcCtrl]

MhiAcCtrl:
  id: mhi_ac
  frame_size: 33
  sck_pin: 8
  mosi_pin: 38
  miso_pin: 39
  rx_driver: rmt_cs_spi
  command_worker: true

climate:
  - platform: MhiAcCtrl
    mhi_ac_ctrl_id: mhi_ac
    name: Air Conditioner
```

No physical CS wire or separate `tx_driver` is required with `rmt_cs_spi`. The component defaults remain `fast_gpio_rx`, 20-byte frames and `command_worker: false` if those settings are omitted. Do not change an existing working configuration solely to adopt the recommended transport.

For the full process, including first startup and receive-only checks, see [Installation](docs/INSTALLATION.md). Coming from another MHI ESPHome implementation? See [Migration](docs/MIGRATION.md).

## Examples

| Example | Purpose |
|---|---|
| [rmt_cs_spi.yaml](examples/rmt_cs_spi.yaml) | Preferred ESP32/ESP32-S3 hardware-assisted setup |
| [simple.yaml](examples/simple.yaml) | Conservative FastGPIO setup |
| [full.yaml](examples/full.yaml) | Comprehensive entity and sensor reference |
| [external_sensor.yaml](examples/external_sensor.yaml) | External room-temperature input |
| [simple-energy-measurement.yaml](examples/simple-energy-measurement.yaml) | Estimated power and session energy |
| [UniversalAircoController.yaml](examples/UniversalAircoController.yaml) | Universal Airco Controller v1.0 board example |

For the board-specific installation with photographs, see the [Universal Airco Controller guide](UniversalAircoController/README.md). Example pin mappings are not universal.

## Available entities

| Entity type | Examples |
|---|---|
| Climate | Mode, setpoint, current temperature, fan |
| Select | Fan speed, vertical and horizontal vanes |
| Switch | Active Mode, 3D Auto, Outdoor Unit Silent Mode (where supported) |
| Sensor | Temperature, compressor frequency, current, fan speed, energy, run time |
| Binary / text sensor | Power, defrost, error code, protection state, optional diagnostics |

Not every entity is supported by every unit. Operation-data values are validity-gated; an unsupported sensor may remain unavailable. Estimated power/energy is not a substitute for measured electrical consumption.

See the complete [configuration reference](docs/CONFIGURATION.md).

## Documentation

| Guide | Purpose |
|---|---|
| [Installation](docs/INSTALLATION.md) | Wiring, board selection and first startup |
| [Configuration](docs/CONFIGURATION.md) | YAML, defaults, entities and actions |
| [Compatibility](docs/COMPATIBILITY.md) | Hardware evidence and feature limitations |
| [Migration](docs/MIGRATION.md) | Moving from another implementation or older configuration |
| [Troubleshooting](docs/TROUBLESHOOTING.md) | Common symptoms and practical checks |
| [Driver selection](docs/drivers/README.md) | Advanced transport options and tuning |
| [Diagnostics](docs/DIAGNOSTICS.md) | Runtime counters and interpretation |
| [Architecture](docs/ARCHITECTURE.md) | Internal ownership and command/transport contracts |
| [MHI protocol findings](docs/FINDINGS_MHI_PROTOCOL.md) | Bus and protocol reference |
| [Validation](docs/VALIDATION.md) | Release gates and hardware testing |
| [Changelog](CHANGELOG.md) | Version history and release limitations |
| [Research notes](docs/notes/) | Detailed engineering investigations |

## Contributing

Hardware reports are particularly useful: include the exact indoor-unit model, board, frame size, transport, worker setting, ESPHome version, command results, soak duration and final counters. Both successful and unsuccessful results help establish compatibility.

Use the [repository issue forms](https://github.com/Astute4185/MHI-AC-Ctrl-ESPHome_ESP-IDF/issues/new/choose) for bug reports, hardware validation and protocol findings. Remove secrets from logs and YAML before sharing.

For development and test requirements, see [CONTRIBUTING.md](CONTRIBUTING.md).

## Credits

This project builds on prior MHI reverse-engineering and ESPHome integration work.

- Upstream ESPHome project base: [ginkage/MHI-AC-Ctrl-ESPHome](https://github.com/ginkage/MHI-AC-Ctrl-ESPHome)
- Bus capture and trace reference: [absalom-muc/MHI-AC-Trace](https://github.com/absalom-muc/MHI-AC-Trace)
- FastGPIO inspiration/reference work: [RobertJansen1/MHI-AC-Ctrl-ESPHome esp32_errors branch](https://github.com/RobertJansen1/MHI-AC-Ctrl-ESPHome/tree/esp32_errors)
- RMT-derived chip-select and ESP32 SPI slave approach: [hberntsen/mhi-ac-ctrl-esp32](https://github.com/hberntsen/mhi-ac-ctrl-esp32)
- Outdoor Unit Silent Mode protocol discovery and implementation reference: [hberntsen/mhi-ac-ctrl-esp32 commit 538b341](https://github.com/hberntsen/mhi-ac-ctrl-esp32/commit/538b3412b4e013d6f732f47736f8446a211ec737)
- Original reverse-engineering lineage and MHI protocol work from the wider `MHI-AC-Ctrl` community

## License

[MIT License](LICENSE).
