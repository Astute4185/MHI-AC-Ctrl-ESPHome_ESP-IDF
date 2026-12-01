# Validation

This document defines the ongoing software and hardware release gates. Record results against the candidate revision; a passing software gate does not establish hardware timing correctness.

## Software gates

Run the standard validation gate:

```bash
./scripts/release-gate.sh validate
```

Run the full compile and footprint gate:

```bash
set -o pipefail
rm -rf tests/components/MhiAcCtrl/.esphome
./scripts/release-gate.sh compile \
  2>&1 | tee transport-release-gate.log

python3 scripts/transport-footprint-report.py \
  | tee transport-footprint.csv
```

The release gate covers:

- C++ and Python formatting/lint checks;
- normal host unit tests;
- ASan/UBSan host unit tests;
- repository and host-test manifest hygiene;
- local Markdown links and heading anchors;
- public example ESPHome configuration validation against the checked-out component;
- ESPHome compile-fixture configuration validation;
- representative ESP-IDF compilation when `compile` is selected.

## Architecture invariants

The automated checks enforce the following invariants:

- `MhiTransportManager` is non-owning and transport-agnostic;
- codegen constructs and injects the selected primary transport;
- hardware-assisted builds include only their primary transport and internal FastGPIO recovery;
- obsolete controller transport setters are not emitted;
- transport implementation files remain in the flat component source layout;
- deleted host tests cannot remain referenced by `scripts/test.sh`;
- new C++ unit tests cannot be added without updating the explicit host-test manifest.

## Hardware release criteria

Before releasing a change that affects the transport or runtime, complete or explicitly waive the following. These criteria do not imply that the current release candidate has passed them:

- preferred hardware-assisted transport startup and status reception;
- power, mode, setpoint, fan, vertical vane, and horizontal vane confirmation;
- operation-data continuity;
- Active Mode RX-only behaviour;
- forced primary failure and FastGPIO recovery;
- safe mode when both transports are unavailable;
- at least 24 hours on the preferred primary transport;
- at least 12 hours after forced FastGPIO recovery;
- no reboot, transport flapping, stale command replay, or queue growth.

Any waiver should be stated in the pull request and release notes as **hardware validation pending**.

## Release evidence

Attach or record:

- output from `./scripts/release-gate.sh compile`;
- `transport-footprint.csv`;
- ESPHome and ESP-IDF versions;
- compile targets covered;
- hardware test logs when available;
- known warnings and deferred work.

## Transport compile matrix

This matrix separates source/toolchain compatibility from hardware validation.

A successful compile proves that the selected MHI transport code and shared component build against the ESPHome and ESP-IDF target. It does not prove that GPIO timing, interrupt latency, SPI/RMT behaviour, electrical levels, or MHI command timing work on physical hardware.

### Representative gate

The default gate remains intentionally small:

```bash
./scripts/compile-tests.sh compile representative
```

It covers the current material transport boundaries:

- ESP32-C3 FastGPIO selection;
- ESP32 `rmt_cs_spi`;
- ESP32-S3 `rmt_cs_spi`;
- ESP32-S3 split `rmt_spi_rx` with `fast_gpio_tx`.

All four representative fixtures instantiate `outdoor_unit_silent_mode`. This keeps the new switch schema, generated C++ platform, opdata-backed state path, and Silent Mode command integration under compile coverage across each material TX-capable transport boundary. Compile success does not establish that a particular air-conditioner model implements the `0xDD` Silent Mode response group.

### Extended portability gate

Run the complete optional matrix with:

```bash
./scripts/compile-tests.sh validate extended
./scripts/compile-tests.sh compile extended
```

The portability fixtures use `external_clock_rx` with `tx_driver: none`. Because `external_clock_rx` includes the internal FastGPIO recovery path, each portability build compiles:

- the shared component, protocol, command, state, publication, and diagnostic code;
- the external-clock RX backend;
- the FastGPIO RX recovery backend;
- the null TX backend;
- split transport and transport-manager wiring;
- normal ESPHome Wi-Fi and API support.

Targets:

| ESPHome variant | Toolchain note | Hardware claim |
|---|---|---|
| ESP32 | ESP-IDF recommended by pinned ESPHome | Compile coverage only for this fixture |
| ESP32-S2 | ESP-IDF recommended by pinned ESPHome | Not hardware-validated |
| ESP32-S3 | ESP-IDF recommended by pinned ESPHome | Other S3 transports have hardware evidence; this RX-only fixture is compile coverage |
| ESP32-C2 | ESP-IDF recommended by pinned ESPHome | Not hardware-validated |
| ESP32-C3 | ESP-IDF recommended by pinned ESPHome | Compile coverage; runtime validation still required |
| ESP32-C5 | ESP-IDF recommended by pinned ESPHome | Not hardware-validated |
| ESP32-C6 | ESP-IDF recommended by pinned ESPHome | Not hardware-validated |
| ESP32-C61 | ESP-IDF recommended by pinned ESPHome | Not hardware-validated |
| ESP32-S31 | Requires ESP-IDF 6.1 or newer; selected through ESPHome `recommended` | Not hardware-validated |

Thread and Zigbee are deliberately not enabled. C5, C6 and S31 are present because they are Wi-Fi-capable ESP variants, not because their 802.15.4 features are in scope.

### Driver scope

The extended matrix does not claim that every hardware-assisted backend works on every chip.

- `external_clock_rx` and the generic FastGPIO RX fallback are compile-enabled across the Wi-Fi ESP32 variants.
- `rmt_spi_rx` remains ESP32-S3-specific.
- `rmt_cs_spi` remains limited to ESP32 and ESP32-S3 until a target-specific implementation is added.
- FastGPIO TX remains enabled only where the current implementation is supported; portability fixtures are RX-only.

Hardware support should only be documented after physical testing with the board, MHI unit, frame size, commands, soak duration, and final counters recorded.

## Hardware validation workflow

Before a pull request:

```bash
./scripts/lint.sh fix
./scripts/test.sh
./scripts/compile-tests.sh
```

`compile-tests.sh` compiles the representative four-target matrix by default.

Record:

```text
ESP chip and revision
board/module
ESPHome version
ESP-IDF version
AC model
frame size
fan profile
SCK/MOSI/MISO pins
RX selection and effective TX
command-worker settings
tuning overrides
```

Then verify:

```text
valid_frames increases
invalid_frames remains zero
checksum_failures remains zero
signature_misses and sync_losses remain zero on complete-frame hardware paths
dropped_bytes remains zero
commands physically apply and confirm
retry_exhaustions remains zero
staged_timeouts remains zero
pending_confirmation_mask returns to zero
opdata continues to publish
Home Assistant matches confirmed AC feedback
queue, overwrite, drop, SPI, and RMT counters remain bounded and understood
```

Complete a command matrix before beginning a long soak.

## Soak-test record

Include:

```text
start and end time
total duration
logging configuration
Wi-Fi/API reconnect events
commands issued
opdata fields observed
end-of-test common diagnostics
end-of-test driver-specific diagnostics
crashes, watchdog resets, safe-mode boots
all anomalies and whether their counters continued increasing
```

Recommended sequence:

1. DEBUG bring-up and complete command test.
2. Several hours with MHI diagnostics visible.
3. A 24-48 hour lower-noise soak.
4. Final reconnect with MHI INFO diagnostics enabled.

## Reporting a hardware result

Attach:

- the hardware/configuration record;
- the final common diagnostic lines;
- the relevant driver-specific line;
- command test results;
- opdata behaviour;
- every non-default tuning value;
- an explanation of any non-zero counters.

A result is repeatable only when the maturity statement is tied to a specific ESP chip, board, AC model, and configuration.

For counters and command test scope, see [Diagnostics](DIAGNOSTICS.md). For current hardware evidence, see [Compatibility](COMPATIBILITY.md).


## v1.0.0 release sign-off

ESP32 and ESP32-S3 are established supported targets: the maintainer reports months of operation on M5Stack Atom boards with Fokse adapters. This is existing runtime evidence, not a new controlled soak against the final tag. For a documentation/tooling-only release preparation, reuse established hardware evidence when runtime code and relevant configuration are unchanged; record the basis for reuse and repeat checks affected by runtime changes. Record the software gate against the exact release revision.

| Gate | Required evidence | Status |
|---|---|---|
| ESP32 `rmt_cs_spi` | Established hardware comparison tests and deployment history; record relevant changes since validation | Supported — months of operation reported |
| ESP32-S3 `rmt_cs_spi` | Established hardware comparison tests and deployment history; record relevant changes since validation | Supported — months of operation reported |
| Recovery / safe mode | Forced failure, 12h recovery soak, no stale replay | Pending |
| 20-byte hardware claim | Actual unit and frame evidence, or explicitly limit the claim | Pending |
| Model-dependent controls | Confirm supported features; record unverified features | Pending |
| Software gate | Release validation workflow success for final candidate SHA | Pending |
| Documentation and release notes | Review compatibility matrix, changelog and pinned examples | Pending |

### Publish a stable release

1. Review existing hardware evidence, repeat affected runtime checks where necessary, and document any unverified areas or explicit waivers. Update [Compatibility](COMPATIBILITY.md), the [README](../README.md) and [Changelog](../CHANGELOG.md) to reflect actual outcomes. Change the Unreleased heading to the release version and date.
2. On the final release-preparation branch, pin the examples and installation snippets:

   ```bash
   python3 scripts/check-docs.py --pin-tag v1.0.0
   python3 scripts/check-docs.py --release-ref v1.0.0
   git diff
   ```

   This changes eight current project references. Until the tag exists, the pinned Git URLs cannot be used by end users. CI validates examples using the checked-out local component instead.
3. Merge the candidate. In GitHub Actions, run **Release validation** against the final master revision with `release_ref: v1.0.0`. Check the workflow succeeded and download the validation artifact containing the candidate SHA, gate log and footprint CSV. Do not tag a different commit from the tested one.
4. Verify hardware evidence and review the final changelog. Tag the tested commit, push the tag, and verify the tagged source is accessible. Replace `TESTED_SHA` below with the exact SHA in the artifact, not an unverified branch head.

   ```bash
   git fetch origin --tags
   git tag -a v1.0.0 TESTED_SHA -m "v1.0.0"
   git push origin refs/tags/v1.0.0
   ```

5. Validate a public example from the tag with real local secrets (without flashing), then create the GitHub release from the existing tag. Include the reviewed changelog, hardware coverage, known limitations and any waivers. The workflow does not publish anything automatically. No generic firmware binaries are required.
6. Keep stable releases immutable. For subsequent fixes, publish a new version rather than moving an existing tag. On development branches, set references to `master` when testing development code; tagged sources remain pinned.

The release workflow runs lint, host tests, sanitizers, documentation checks, all public example schema checks and the representative ESPHome compile gate. Extended portability compilation remains optional. The local link checker covers inline relative Markdown links and heading anchors, not external URLs or all Markdown syntax. The public example check uses temporary dummy secrets and does not compile or flash the examples.
