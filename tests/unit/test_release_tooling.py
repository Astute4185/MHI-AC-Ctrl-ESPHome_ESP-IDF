#!/usr/bin/env python3
import contextlib
import importlib.util
import io
import subprocess
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]


def load_script(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / "scripts" / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


DOCS = load_script("check-docs")
EXAMPLES = load_script("validate-examples")


class ReleaseToolingTests(unittest.TestCase):
    def test_links_and_anchors(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            (root / "README.md").write_text(
                "[ok](guide.md#same-1)\n[missing](guide.md#bad)\n"
                "[missing](absent.md)\n[external](https://example.com)\n"
                "```md\n[ignored](missing.md)\n```\n", encoding="utf-8"
            )
            (root / "guide.md").write_text("# Same\n# Same\n", encoding="utf-8")
            count, errors = DOCS.check_links(root)
            self.assertEqual(count, 3)
            self.assertEqual(len(errors), 2)

    def test_pin_and_check(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            (root / "docs").mkdir()
            (root / "examples").mkdir()
            for path in DOCS.source_files(root):
                path.write_text(
                    "      url: https://github.com/Astute4185/MHI-AC-Ctrl-ESPHome_ESP-IDF\n"
                    "      ref: master\n", encoding="utf-8"
                )
            self.assertTrue(DOCS.check_refs(root, "v1.0.0"))
            self.assertFalse(DOCS.check_refs(root, "v1.0.0", pin=True))
            self.assertFalse(DOCS.check_refs(root, "v1.0.0"))
            self.assertTrue(DOCS.check_refs(root, "v1.0.1"))

    def test_local_example_rewrite(self):
        for path in sorted((ROOT / "examples").glob("*.yaml")):
            with self.subTest(path=path.name):
                original = path.read_text(encoding="utf-8")
                for ref in ("master", "v1.0.0"):
                    candidate = DOCS.SOURCE.sub(lambda m: m.group(1) + ref, original)
                    local = EXAMPLES.local_config(candidate)
                    self.assertIn("type: local", local)
                    self.assertNotIn("ref: " + ref, local)
                    self.assertIn("!secret wifi_ssid", local)
        with self.assertRaises(ValueError):
            EXAMPLES.local_config("invalid source")

    def test_example_validation_reports_errors_and_continues(self):
        examples = sorted((ROOT / "examples").glob("*.yaml"))
        expected = [path.name for path in examples]
        self.assertIn("full.yaml", expected)
        visited = []

        def fake_config(args, **kwargs):
            name = Path(args[-1]).name
            visited.append(name)
            if name == "full.yaml":
                return subprocess.CompletedProcess(args, 2, stdout="Missing required configuration key")
            return subprocess.CompletedProcess(args, 0, stdout="Valid configuration dump")

        stderr = io.StringIO()
        with (
            patch.object(EXAMPLES.subprocess, "run", side_effect=fake_config),
            contextlib.redirect_stdout(io.StringIO()),
            contextlib.redirect_stderr(stderr),
            self.assertRaises(SystemExit) as failure,
        ):
            EXAMPLES.main()
        self.assertEqual(visited, expected)
        self.assertIn("full.yaml", str(failure.exception))
        self.assertIn("Missing required configuration key", stderr.getvalue())
        self.assertIn("FAILED: full.yaml (exit 2)", stderr.getvalue())
        self.assertNotIn("Valid configuration dump", stderr.getvalue())


if __name__ == "__main__":
    unittest.main()
