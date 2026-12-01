# Compatibility

This is the hardware evidence register for the integration. ESP32 and ESP32-S3 with ESP-IDF are the supported runtime targets. The maintainer reports months of real-world operation on both chip families using M5Stack Atom boards with Fokse adapter boards. Release-specific checks are tracked separately in [Validation](VALIDATION.md). A supported chip is not a guarantee that a particular board, AC model or feature works.

## Support classifications

| Classification | Meaning |
|---|---|
| Supported | Hardware-validated configuration with established real-world operation |
| Compatibility | Hardware-tested alternative with known trade-offs; not a universal hardware guarantee |
| Experimental | Known runtime limitations or incomplete hardware validation; not recommended for production |
| Compile-tested | Source/toolchain coverage only; runtime operation is not established |
| Not supported | Configuration not available for that target |

## Transport matrix

| Transport | ESP32 | ESP32-S3 | ESP32-C3 | Worker guidance |
|---|---|---|---|---|
| `rmt_cs_spi` | Supported | Supported | Not supported | Worker and no-worker tested; recommended example enables worker |
| `fast_gpio_rx` + `fast_gpio_tx` | Compatibility | Compatibility | Compile-tested | Disabled for baseline |
| `rmt_spi_rx` + `fast_gpio_tx` | Not supported | Compatibility | Not supported | Disabled |
| `external_clock_rx` + `fast_gpio_tx` | Experimental | Experimental | Experimental (runtime unverified) | Disabled for engineering tests |

Extended RX-only portability fixtures cover additional ESP32 variants; see [Validation](VALIDATION.md#transport-compile-matrix). They do not demonstrate full-duplex or runtime compatibility. On C3, the representative FastGPIO fixture is compile-tested, not hardware-tested. The extended external-clock fixture is RX-only.

## Current status

The primary runtime targets are the original **ESP32** and **ESP32-S3**, both using ESP-IDF. Core climate, fan, vane, 3D Auto, command-confirmation, worker, diagnostics, and transport work is implemented and hardware-tested on the available units.

- `fast_gpio_rx` with `fast_gpio_tx` remains the conservative compatibility baseline and the internal recovery path for hardware-assisted transports. Hardware validation on both ESP32 and ESP32-S3 showed clean protocol RX and reliable semantic commands, with the known cost of roughly 200 ms-class synchronous RX loop occupancy.
- `external_clock_rx` with `fast_gpio_tx` is **experimental**. Testing on both ESP32 and ESP32-S3 showed intermittent checksum/synchronisation corruption. The no-worker path is more reliable for commands, but the RX integrity issue remains, so this backend is not currently release-validated.
- `rmt_spi_rx` with `fast_gpio_tx` is a validated hardware-assisted split path on ESP32-S3 and completed an approximately 47.5-hour soak with clean RX protocol health. Hardware comparison testing showed `command_worker: false` is strongly preferred because worker polling materially increases FastGPIO TX misses and command-confirmation failures.
- `rmt_cs_spi` is the preferred consolidated FIFO-backed full-duplex path for the original dual-core ESP32 and ESP32-S3. It owns RX and TX, derives an internal chip-select boundary from the SCK idle gap, and uses `SPI_DMA_DISABLED` because 20-byte and 33-byte MHI frames fit within the SPI slave FIFO transaction capacity. Both worker and no-worker configurations have passed hardware comparison tests. The maintainer reports months of real-world operation on both chip families.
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
| ESP32 | M5Stack Atom (original ESP32) with Fokse adapter | `rmt_cs_spi` for preferred full-duplex operation; `fast_gpio_rx` as the compatibility fallback | **Supported — months in operation** | `rmt_cs_spi` passed 33-byte RX/TX and command testing with and without the command worker. `external_clock_rx` remains experimental because intermittent RX corruption was reproduced on this target. |
| ESP32-S3 | M5Stack Atom S3 Lite with Fokse adapter | `rmt_cs_spi` for preferred full-duplex operation; `rmt_spi_rx` with `fast_gpio_tx` as the validated split alternative; `fast_gpio_rx` as compatibility fallback | **Supported — months in operation** | `rmt_spi_rx` is clean with the worker disabled. `external_clock_rx` remains experimental because intermittent RX corruption was reproduced on this target. |
| ESP32-C3 | No runtime-validated board yet | `fast_gpio_rx` with `fast_gpio_tx` | **Compile-tested only** | Representative compile coverage exists, including 20-byte frames and the three-speed fan profile. Runtime behaviour is not validated. |

Add tested boards or modules to the matching chip row as results become available. This table summarises chip-level evidence; use the register below for individual AC combinations.


See [the driver guide](drivers/README.md) for target-specific restrictions and configuration.

## Air-conditioner compatibility register

The repository's existing findings identify frame sizes, transports and test outcomes but do not consistently identify the exact indoor-unit model or the board-to-model pairing. The following combines recorded test results and maintainer-reported deployment history, not a list of certified AC models. Do not infer a model number from example YAML or issue-template placeholders.

| Indoor-unit model | Frame size | Board / chip | Transport / worker | Evidence |
|---|---|---|---|---|
| Not recorded | 33 in recorded comparison tests | M5Stack Atom / ESP32 with Fokse adapter | `rmt_cs_spi`; worker on and off comparison-tested | Months of real-world operation (maintainer report); RX/TX and command tests passed; see [SPI findings](notes/FINDINGS_SPI_TRANSPORTS.md) |
| Not recorded | Not explicitly paired | M5Stack Atom / ESP32-S3 with Fokse adapter | `rmt_cs_spi`; worker on and off comparison-tested | Months of real-world operation (maintainer report); full-duplex tests passed; see [SPI findings](notes/FINDINGS_SPI_TRANSPORTS.md) |
| Not recorded | 33 | ESP32-S3 | `rmt_spi_rx` + FastGPIO TX, worker off recommended | Approx. 47.5-hour clean RX soak documented; see [SPI findings](notes/FINDINGS_SPI_TRANSPORTS.md) |
| Not recorded | 33 | Not explicitly paired | Not explicitly paired | 80-case louver/3D Auto matrix passed; see [louver findings](notes/FINDINGS_LOUVERS_3D_AUTO.md) |
| Not recorded | 20 | ESP32-C3 fixture | FastGPIO | Compile coverage only; not a physical AC result |

Exact deployment start dates, AC model numbers, worker settings and release SHAs for the long-running installations have not been supplied. The long-running evidence is maintainer-reported rather than a newly recorded controlled soak.

The SRK ZS-S timing reference in [MHI protocol findings](FINDINGS_MHI_PROTOCOL.md) is protocol evidence, not a runtime compatibility result for this integration. The [Universal Airco Controller guide](../UniversalAircoController/README.md) documents a board-specific installation, not an exhaustive model matrix.

## Feature compatibility

| Feature | Conditions |
|---|---|
| Core climate and vertical vanes | Implemented for the supported frame layouts; verify physical control and feedback on your unit |
| Horizontal vanes and 3D Auto | Extended 33-byte layout; model-dependent |
| Fan profile | `four_speed` default; `three_speed` for appropriate units; verify Quiet behaviour |
| Half-degree target temperature | Optional; unit may round to whole degrees |
| Outdoor Unit Silent Mode | Optional, model-dependent; wider hardware validation pending; not the indoor fan Quiet setting |
| Operation-data sensors | Only fields returned by the unit become valid; not all models expose every field |
| External room temperature | Optional; verify timeout and fallback behaviour before relying on it |

## Report a new hardware result

Use the [hardware validation issue form](https://github.com/Astute4185/MHI-AC-Ctrl-ESPHome_ESP-IDF/issues/new/choose). Include:

- Exact indoor-unit model and, if relevant, outdoor-unit model.
- Board/module, ESP chip, adapter revision and verified pin mapping.
- Frame size, fan profile, RX/TX selection, worker setting and non-default tuning.
- Component revision/tag and ESPHome/ESP-IDF versions.
- Features exercised, physical confirmation results, soak duration, final counters and anomalies.

Follow [Validation](VALIDATION.md#hardware-validation-workflow) for the repeatable workflow. Add a model-specific row only when the configuration and result are documented; failed and inconclusive tests should be labelled rather than removed.
