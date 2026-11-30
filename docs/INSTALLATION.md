# Installation

The component requires ESPHome on ESP32-class hardware using ESP-IDF. See [Compatibility](COMPATIBILITY.md) before selecting hardware.

## Hardware assumptions

The MHI bus exposes SCK, MOSI, and MISO, with the air conditioner acting as the clock master. There is no physical chip-select line. Confirm the GPIO pin mapping for the specific board and installation before flashing; example pin numbers are not universal.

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

## Examples

| Example | Purpose | Transport |
|---|---|---|
| [`examples/simple.yaml`](../examples/simple.yaml) | Minimal conservative starting point | `fast_gpio_rx` with automatically selected `fast_gpio_tx` |
| [`examples/rmt_cs_spi.yaml`](../examples/rmt_cs_spi.yaml) | Minimal hardware-assisted ESP32/ESP32-S3 configuration | Integrated `rmt_cs_spi` with `command_worker` |
| [`examples/full.yaml`](../examples/full.yaml) | Full entity and sensor configuration | Integrated `rmt_cs_spi` with `command_worker` |
| [`examples/external_sensor.yaml`](../examples/external_sensor.yaml) | Home Assistant room-temperature input | Integrated `rmt_cs_spi` with `command_worker` |
| [`examples/simple-energy-measurement.yaml`](../examples/simple-energy-measurement.yaml) | Estimated power and session energy | Integrated `rmt_cs_spi` with `command_worker` |
| [`examples/UniversalAircoController.yaml`](../examples/UniversalAircoController.yaml) | Universal Airco Controller v1.0 | Integrated `rmt_cs_spi` with board-specific pins |

The example pin values are not universal. Confirm the board mapping before flashing. The Universal Airco Controller installation guide is in [`../UniversalAircoController/README.md`](../UniversalAircoController/README.md).

For the component YAML and entity options, see [Configuration](CONFIGURATION.md). For recommended transport configurations, see [Driver selection](drivers/README.md).
