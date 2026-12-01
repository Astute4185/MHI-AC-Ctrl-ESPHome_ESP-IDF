#!/usr/bin/env python3
"""Validate all public ESPHome examples using the checked-out component.

Temporary YAML and dummy secrets are isolated from real device configurations.
No firmware is compiled or flashed by this check.
"""

import base64
import re
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SOURCE = re.compile(
    r"(?m)^  - source:\n      type: git\n"
    r"      url: https://github\.com/Astute4185/MHI-AC-Ctrl-ESPHome_ESP-IDF\n"
    r"      ref: (?:master|v\d+\.\d+\.\d+)\n    components: \[MhiAcCtrl\]$"
)


def local_config(text):
    # JSON quoting is valid YAML and protects paths containing spaces.
    import json

    replacement = (
        "  - source:\n      type: local\n"
        f"      path: {json.dumps(str(ROOT / 'components'))}\n"
        "    components: [MhiAcCtrl]"
    )
    result, count = SOURCE.subn(lambda _: replacement, text)
    if count != 1:
        raise ValueError("Expected exactly one public MhiAcCtrl Git source block")
    return result


def main():
    examples = sorted((ROOT / "examples").glob("*.yaml"))
    if not examples:
        raise SystemExit("No public examples found")
    failures = []
    with tempfile.TemporaryDirectory(prefix="mhi-example-validation-") as temporary:
        directory = Path(temporary)
        key = base64.b64encode(bytes(range(32))).decode("ascii")
        (directory / "secrets.yaml").write_text(
            f'api_encryption_key: "{key}"\n'
            'ota_password: "example-only-password"\n'
            'wifi_ssid: "example-network"\n'
            'wifi_password: "example-wifi-password"\n'
            'fallback_ap_password: "example-ap-password"\n',
            encoding="utf-8",
        )
        for example in examples:
            target = directory / example.name
            target.write_text(local_config(example.read_text(encoding="utf-8")), encoding="utf-8")
            print(f"Validating {example.relative_to(ROOT)}", flush=True)
            result = subprocess.run(
                ["esphome", "config", str(target)], stdout=subprocess.PIPE, text=True, check=False
            )
            if result.returncode != 0:
                failures.append(example.name)
                if result.stdout:
                    print(result.stdout.rstrip(), file=sys.stderr, flush=True)
                print(f"FAILED: {example.name} (exit {result.returncode})", file=sys.stderr, flush=True)
    if failures:
        raise SystemExit(f"ESPHome example validation failed: {', '.join(failures)}")
    print(f"ESPHome example validation passed ({len(examples)} configurations)")


if __name__ == "__main__":
    main()
