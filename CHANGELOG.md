# Changelog

This project uses versioned source releases for ESPHome external components. See the [compatibility matrix](docs/COMPATIBILITY.md) for hardware evidence and [migration guide](docs/MIGRATION.md) for adoption from other implementations.

## Unreleased — planned v1.0.0

First stable release planned for the independently developed ESP-IDF implementation. This section is a release candidate summary, not a statement that release validation is complete.

### Climate and monitoring

- Native ESPHome climate integration with power, mode, setpoint and fan control.
- Support for 20-byte and 33-byte MHI frame layouts, three- and four-speed fan profiles, vertical/horizontal vanes and 3D Auto where supported.
- Model-dependent Outdoor Unit Silent Mode using confirmed operation-data feedback.
- Operation-data sensors, error reporting, external room-temperature input, estimated power and session energy.

### Communication and reliability

- Integrated `rmt_cs_spi` transport for ESP32 and ESP32-S3 with an internally derived chip-select boundary. Both are hardware-validated, with months of maintainer-reported operation on M5Stack Atom boards and Fokse adapters.
- FastGPIO compatibility and recovery paths; ESP32-S3 split `rmt_spi_rx` alternative.
- Command confirmation, bounded retries, duplicate suppression and latest-intent handling.
- Runtime Active Mode, transport diagnostics, recovery and safe-mode behaviour.

### Engineering and installation

- Modular transport implementations with shared protocol, state and command processing.
- Host regression tests, ASan/UBSan and representative ESPHome compilation gates.
- Consolidated installation, configuration, compatibility, troubleshooting and developer documentation.
- Checked public YAML examples and a manual release gate.

### Known limitations

- Hardware support is established on the tested ESP32 and ESP32-S3 installations; release-specific verification and unverified combinations are tracked in [Validation](docs/VALIDATION.md).
- ESP32-C3 is compile-tested only; other portability targets do not imply full runtime support.
- `external_clock_rx` remains experimental due to RX integrity issues.
- Availability of extended controls, Silent Mode and operation data depends on the AC model.
- The declared minimum ESPHome version is not a guarantee of validation across all intermediate versions; the CI version is pinned in `requirements-ci.txt`.

Update this section to the actual release version and date only after the release evidence has been reviewed. Retain any applicable limitations and explicit waivers.
