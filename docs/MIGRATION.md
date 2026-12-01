# Migrating from other MHI controllers

Already controlling a Mitsubishi Heavy Industries air conditioner with another community implementation? This guide explains how to move to MHI-AC-Ctrl for ESPHome (ESP-IDF) while retaining compatible hardware and minimising disruption to Home Assistant.

The project builds on the work of the [original MHI-AC-Ctrl project](https://github.com/absalom-muc/MHI-AC-Ctrl), [MHI-AC-Ctrl-ESPHome](https://github.com/ginkage/MHI-AC-Ctrl-ESPHome) and [mhi-ac-ctrl-esp32](https://github.com/hberntsen/mhi-ac-ctrl-esp32). Migration is a configuration and firmware change, not a guaranteed drop-in replacement for every board or implementation.

## 1. Check your existing hardware

| Existing installation | Migration approach |
|---|---|
| ESP8266-based controller | Replace the microcontroller or controller board with a compatible ESP32-class device. Reuse the adapter only if its electrical design supports the replacement. |
| ESP32 or ESP32-S3 controller | Existing hardware may be reusable with ESP-IDF firmware, subject to board, pin and electrical compatibility. |
| Other ESP32 variants | Check the [compatibility matrix](COMPATIBILITY.md) before migrating; compilation alone does not establish hardware support. |
| Custom or third-party adapter | Verify the adapter's supply, signal levels, pin mapping and connector compatibility. |

No physical chip-select connection is required for `rmt_cs_spi`. Do not change wiring simply to adopt the hardware-assisted transport. See [Installation](INSTALLATION.md) for electrical safety and hardware requirements.

## 2. Back up your working installation

Before changing firmware, record:

- The current firmware or source revision, configuration and secrets.
- The ESP board and adapter model, SCK/MOSI/MISO GPIO mapping and known frame size (20 or 33 bytes).
- Existing climate controls, optional sensors and Home Assistant entity IDs.
- A working recovery or flashing method.

Disable automations that send AC commands during migration. Retain the original controller or a known-good firmware configuration for rollback.

## 3. Select a new ESPHome configuration

Start from an example in this repository rather than assuming an existing configuration can be used unchanged.

| Example | When to use it |
|---|---|
| [rmt_cs_spi.yaml](../examples/rmt_cs_spi.yaml) | Preferred hardware-assisted full-duplex transport on ESP32 or ESP32-S3. |
| [simple.yaml](../examples/simple.yaml) | Conservative FastGPIO starting point. |
| [UniversalAircoController.yaml](../examples/UniversalAircoController.yaml) | Documented Universal Airco Controller v1.0 board configuration. |
| [full.yaml](../examples/full.yaml) | Reference for optional entities after basic control is working. |

Use `framework.type: esp-idf` and the correct board definition. If migrating from another ESPHome component, replace its MHI external-component source with the source shown in [Installation](INSTALLATION.md). Do not load two implementations of `MhiAcCtrl` simultaneously.

If migrating from standalone firmware or an MQTT-based controller, start with a complete ESPHome device configuration. Existing firmware settings and MQTT topics are not imported automatically.

## 4. Transfer the essential settings

| Existing setting | What to configure |
|---|---|
| Device name and network settings | ESPHome device configuration, Wi-Fi, API and OTA settings. |
| SCK, MOSI and MISO pins | `sck_pin`, `mosi_pin`, `miso_pin` under `MhiAcCtrl`. Use the verified mapping for the actual board. |
| Frame length | `frame_size: 20` or `frame_size: 33`, matching the unit. |
| Climate control | A `MhiAcCtrl` climate entity linked to the component ID. |
| Fan and vane controls | Select the fan profile and add supported vane entities. Horizontal vanes and 3D Auto require 33-byte frames. |
| Optional telemetry and external room temperature | Recreate supported entities and inputs using the [configuration reference](CONFIGURATION.md). |

Start with the transport defaults from the chosen example. Do not copy timing parameters or undocumented options from another implementation without checking their meaning in this component. See [Driver selection](drivers/README.md) if an alternative transport is needed.

## 5. Verify basic operation

Validate and compile the new ESPHome configuration before installing it. Follow the safe installation procedure in [Installation](INSTALLATION.md).

After startup, confirm that the configured transport is active, valid frames are being received and the reported climate state matches the air conditioner. Test power, mode, target temperature and fan speed individually. Check returned AC state rather than relying on the requested Home Assistant state alone.

Add optional vane controls, operation-data sensors and other features only after basic control is working. Not every feature is available on every AC model. If you need a receive-only startup for initial checks, follow the receive-only instructions in the installation guide; Active Mode defaults to on after boot.

## 6. Restore Home Assistant integration

Add or reconnect the device through the ESPHome integration. For an existing ESPHome installation, retain device and entity names where practical, but verify the resulting entity IDs in Home Assistant. Device identity and entity registry entries are not guaranteed to carry over between implementations.

If moving from MQTT discovery or another integration, expect to review and possibly replace the existing entities. Update dashboards, automations, scripts and energy monitoring references as needed. Retain old registry entries until the replacement is verified.

Re-enable automations only after physical control and reported state have been checked.

## 7. Roll back if required

If basic communication or control does not work reliably, stop command testing and consult [Troubleshooting](TROUBLESHOOTING.md). Restore the previous known-good configuration and firmware using your established safe flashing procedure. If hardware was changed, safely isolate the controller before restoring the original hardware arrangement.

When reporting a migration problem, include the previous implementation, AC model, board and adapter, frame size, selected transport, ESPHome version and relevant diagnostic logs. This helps distinguish hardware compatibility issues from firmware or configuration differences.
