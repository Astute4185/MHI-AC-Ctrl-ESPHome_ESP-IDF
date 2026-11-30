# Troubleshooting guide

Use the [Diagnostics](DIAGNOSTICS.md) reference for counter definitions and logging guidance. See [Validation](VALIDATION.md) for evidence to include in reports.

## Start here

If the unit behaves unexpectedly, stop sending commands and disable automations. Do not open or rewire a powered AC. See [Installation](INSTALLATION.md#1-hardware-and-electrical-safety).

| Symptom | First check |
|---|---|
| ESPHome configuration rejected | ESP-IDF, board, supported driver, obsolete options and nested tuning blocks |
| Device offline in Home Assistant | ESPHome connectivity, Wi-Fi and API independently of the AC bus |
| Climate unavailable or stale | Startup transport status and increasing `valid_frames` |
| Climate state changes but the unit does not respond | Active Mode, effective TX, frame size and physical confirmation |
| Only one sensor or feature unavailable | Model and frame-layout support, then operation-data freshness |
| Recovery or safe mode reported | Primary transport failure and actual active backend |

Change one variable at a time. Start with defaults and a minimal climate-only configuration, and retain a known-good rollback. Use focused DEBUG telemetry rather than enabling verbose logging for every component; see [logging strategy](DIAGNOSTICS.md#logging-strategy).

## Troubleshooting

### Configuration fails to validate

Check `framework.type: esp-idf`, the ESP32 board/variant, and [supported transports](drivers/README.md#driver-summary). `rmt_cs_spi` rejects a separate `tx_driver`. A nested tuning block must belong to the selected driver. Do not use both a legacy alias and its nested equivalent. Separate `rx_worker` and `tx_worker` options are no longer supported; see [Migration](MIGRATION.md).

### Device online but climate unavailable

Wi-Fi and the ESPHome API can be healthy while the AC bus is not. Check the active driver, frame size and `valid_frames` in focused DEBUG logs. If frames are valid but the entity is not updating, check the component ID and publication state. Do not change the electrical wiring while the unit is powered.

### No valid frames

Check in order:

1. SCK, MOSI, and MISO pins;
2. common ground and electrical connection;
3. `frame_size`;
4. selected driver and chip support;
5. visible SCK activity;
6. active driver names and ready state in `dump_config`.

Do not tune frame-gap values before confirming wiring and frame size.

### Repeated checksum or signature failures

Likely causes:

- wrong frame size;
- incorrect GPIO mapping;
- software-path timing instability;
- electrical noise or level problems;
- incorrect frame-boundary detection.

Compare with `fast_gpio_rx` to separate wiring/protocol problems from a hardware-assisted backend.

### Repeated invalid transaction lengths

For `rmt_spi_rx` and `rmt_cs_spi`:

- confirm the selected driver's `frame_gap_us` is above the inter-byte gap and below the inter-frame gap (legacy alias `rmt_spi_frame_gap_us`);
- confirm the configured frame size;
- determine whether the counter is one fixed startup event or continues increasing;
- review `rmt_rearm_errors`, `queue_errors`, and `result_errors`.

### Commands transmit but do not confirm

Review:

```text
tx_command_frames
tx_command_failures
pending_confirmation_mask
confirmation_timeouts
retries
retry_exhaustions
last_confirmed_mask
last_timeout_mask
physical AC state
```

A transmitted command without matching returned state is not successful.

### Staged timeout

A `staged_timeout` means the command did not reach real TX completion in the expected time. Investigate:

- transport readiness;
- TX completion queue drops;
- driver task state;
- queue/result errors;
- FastGPIO marker/window timing on split paths.

This is different from a confirmation timeout, which occurs after the frame was transmitted.

### Opdata stops updating

Check:

- catalogue `opdata` growth;
- `opdata_slots_full`;
- worker decode merges and field overwrites;
- background attempts and failures;
- confirmation deferrals;
- active pending confirmation;
- worker state.

If status remains healthy but opdata stops, investigate background TX scheduling and catalogue handling rather than RX synchronisation alone.

### Long loop warnings

Use `section_us` to identify the source. A FastGPIO split path can legitimately spend significant time following the external clock, but sustained overruns, missing commands, or stale publications require action.

### Worker-path regression

Temporarily compare with the same pins, frame size and driver, changing only:

```yaml
MhiAcCtrl:
  command_worker: false
```

The worker path is acceptable only when TX completion, semantic confirmation, opdata, publications, and queue health remain correct.

### Sensor remains unavailable

Many opdata fields are model-dependent. A field only becomes available after the AC returns a valid response.

### Fan or vane selection bounces back

Confirmed AC feedback is authoritative. The published selection will return to the decoded state when the unit rejects, clamps, or remaps the request.

Review the command masks, retries, and confirmation state.

### Commands disabled or recovery active

Check the configured and actual active transport, and whether Active Mode is on. `tx_driver: none` intentionally prevents transmission. Active Mode off clears staged/pending work and keeps RX running; it defaults to on after boot.

Hardware-assisted transports include automatic FastGPIO recovery. Recovery is latched until reboot; continued control through recovery is not proof that the primary driver is healthy. If both transports fail, transport safe mode disables TX and commands while retaining diagnostics. Do not repeatedly reboot or force commands to mask an unresolved failure.

Record the primary failure reason and final counters, then compare with a deliberate FastGPIO baseline after checking wiring and frame size. See [Architecture](ARCHITECTURE.md#compile-time-selection-and-recovery).

### Horizontal vanes, 3D Auto or Silent Mode unavailable

Horizontal vane and 3D Auto feedback require 33-byte frames. Verify that your unit supports the feature before enabling the entity. Outdoor Unit Silent Mode is independent of indoor fan Quiet and only publishes after valid Silent Mode operation-data feedback. Unsupported or unanswered fields should not be treated as OFF or zero.

See [Compatibility](COMPATIBILITY.md#feature-compatibility) and [Configuration](CONFIGURATION.md#switches).

## Reporting an issue

Use the [repository issue forms](https://github.com/Astute4185/MHI-AC-Ctrl-ESPHome_ESP-IDF/issues/new/choose). Provide the exact AC model, board, adapter revision, component revision, ESPHome version, frame size, selected/effective transport, worker setting and relevant YAML without secrets. Include startup logs, focused DEBUG counter snapshots before and after the problem, physical AC behaviour, commands attempted and whether recovery occurred. A reproducible minimal configuration is more useful than a long unfiltered log.

See [Validation](VALIDATION.md#reporting-a-hardware-result) for a full hardware report.
