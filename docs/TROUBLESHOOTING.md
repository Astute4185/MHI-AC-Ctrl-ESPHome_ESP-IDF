# Troubleshooting guide

Use the [Diagnostics](DIAGNOSTICS.md) reference for counter definitions and logging guidance. See [Validation](VALIDATION.md) for evidence to include in reports.

## Troubleshooting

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

- confirm `rmt_spi_frame_gap_us` is above the inter-byte gap and below the inter-frame gap;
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

Temporarily compare with:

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
