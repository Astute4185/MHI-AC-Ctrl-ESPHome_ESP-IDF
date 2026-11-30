# MHI-AC-Ctrl for ESPHome (ESP-IDF)

ESPHome external component for controlling Mitsubishi Heavy Industries air conditioners over the MHI SPI-style bus using ESP32-class hardware.

This project is an ESP-IDF-focused rewrite and hardening of the existing MHI-AC-Ctrl ESPHome integration. It keeps the ESPHome and Home Assistant entity model while separating protocol decoding, transport, state, publication, diagnostics, command confirmation, and hardware-driver responsibilities.

Transport drivers are intentionally modular and portable. Each driver owns its ESPHome schema, target restrictions, compile definition, ESP-IDF dependencies, construction, hardware state, and diagnostics. The controller, transport manager, protocol decoder, command coordinator, and entity code depend only on common transport contracts. Adding or adapting a backend therefore requires local driver registration, code-generation wiring, tests, and hardware evidence rather than concrete-driver changes throughout the component.

This is not a clean-room protocol project. It builds on the original community MHI-AC-Ctrl work, upstream ESPHome component behaviour, and public MHI trace and capture knowledge.

## Current status

The primary runtime targets are ESP32 and ESP32-S3 using ESP-IDF. `rmt_cs_spi` is the preferred hardware-assisted transport; FastGPIO is the conservative default and recovery path. `rmt_spi_rx` is a validated ESP32-S3 split alternative with the command worker disabled. `external_clock_rx` remains experimental, and ESP32-C3 has compile coverage only.

See [Compatibility](docs/COMPATIBILITY.md) for the current hardware evidence and limitations.

## Installation

Add this repository as an ESPHome external component.

```yaml
external_components:
  - source:
      type: git
      url: https://github.com/Astute4185/MHI-AC-Ctrl-ESPHome_ESP-IDF
      ref: master
    components: [MhiAcCtrl]
```

For wiring assumptions and initial setup, see [Installation](docs/INSTALLATION.md).

## Examples

| Example | Purpose | Transport |
|---|---|---|
| [`examples/simple.yaml`](examples/simple.yaml) | Minimal conservative starting point | `fast_gpio_rx` with automatically selected `fast_gpio_tx` |
| [`examples/rmt_cs_spi.yaml`](examples/rmt_cs_spi.yaml) | Minimal hardware-assisted ESP32/ESP32-S3 configuration | Integrated `rmt_cs_spi` with `command_worker` |
| [`examples/full.yaml`](examples/full.yaml) | Full entity and sensor configuration | Integrated `rmt_cs_spi` with `command_worker` |
| [`examples/external_sensor.yaml`](examples/external_sensor.yaml) | Home Assistant room-temperature input | Integrated `rmt_cs_spi` with `command_worker` |
| [`examples/simple-energy-measurement.yaml`](examples/simple-energy-measurement.yaml) | Estimated power and session energy | Integrated `rmt_cs_spi` with `command_worker` |
| [`examples/UniversalAircoController.yaml`](examples/UniversalAircoController.yaml) | Universal Airco Controller v1.0 | Integrated `rmt_cs_spi` with board-specific pins |

The example pin values are not universal. Confirm the board mapping before flashing. The Universal Airco Controller installation guide is in [`UniversalAircoController/README.md`](UniversalAircoController/README.md).

## Documentation

| Guide | Purpose |
|---|---|
| [Installation](docs/INSTALLATION.md) | Hardware assumptions and first-time setup |
| [Configuration](docs/CONFIGURATION.md) | Component settings, entities, actions and YAML reference |
| [Compatibility](docs/COMPATIBILITY.md) | Tested hardware and known limitations |
| [Driver selection](docs/drivers/README.md) | Transport configuration and tuning |
| [Troubleshooting](docs/TROUBLESHOOTING.md) | Common issues and investigation steps |
| [Diagnostics](docs/DIAGNOSTICS.md) | Runtime counters and interpretation |
| [Architecture](docs/ARCHITECTURE.md) | Ownership, protocol, command and transport contracts |
| [MHI protocol findings](docs/FINDINGS_MHI_PROTOCOL.md) | Consolidated bus and field reference |
| [Validation](docs/VALIDATION.md) | Release gates, compile matrix and hardware evidence |
| [Research notes](docs/notes/) | Detailed investigations and historical evidence |

## Contributing

Contributions are welcome for bug fixes, documentation, protocol findings, additional hardware validation, and carefully scoped feature work.

Read [`CONTRIBUTING.md`](CONTRIBUTING.md) before changing transport, command, worker, state, or publication behaviour. Pull requests should pass:

```bash
./scripts/lint.sh fix
./scripts/test.sh
./scripts/compile-tests.sh
```

Hardware-dependent changes should include the board, ESP chip, air-conditioner model, frame size, selected transport, worker setting, test duration, focused logs, and final diagnostic counters. Use the repository issue forms for bugs, hardware-validation reports, and protocol findings.

## Credits

This project builds on prior MHI reverse-engineering and ESPHome integration work.

- Upstream ESPHome project base: [ginkage/MHI-AC-Ctrl-ESPHome](https://github.com/ginkage/MHI-AC-Ctrl-ESPHome)
- Bus capture and trace reference: [absalom-muc/MHI-AC-Trace](https://github.com/absalom-muc/MHI-AC-Trace)
- FastGPIO inspiration/reference work: [RobertJansen1/MHI-AC-Ctrl-ESPHome esp32_errors branch](https://github.com/RobertJansen1/MHI-AC-Ctrl-ESPHome/tree/esp32_errors)
- RMT-derived chip-select and ESP32 SPI slave approach : [hberntsen/mhi-ac-ctrl-esp32](https://github.com/hberntsen/mhi-ac-ctrl-esp32)
- Outdoor Unit Silent Mode protocol discovery and implementation reference: [hberntsen/mhi-ac-ctrl-esp32 commit 538b341](https://github.com/hberntsen/mhi-ac-ctrl-esp32/commit/538b3412b4e013d6f732f47736f8446a211ec737)
- Original reverse-engineering lineage and MHI protocol work from the wider `MHI-AC-Ctrl` community

## License

See `LICENSE`.
