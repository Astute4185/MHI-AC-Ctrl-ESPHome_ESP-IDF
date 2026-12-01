#!/usr/bin/env python3
"""Check repository-relative inline Markdown links and release source refs.

This intentionally checks local links only, not external URLs or arbitrary HTML.
"""

import argparse
import re
import sys
from pathlib import Path
from urllib.parse import unquote, urlsplit

ROOT = Path(__file__).resolve().parents[1]
LINK = re.compile(r'\]\(\s*(<[^>]+>|[^\s)]+)(?:\s+"[^"]*")?\s*\)')
HEADING = re.compile(r"^ {0,3}#{1,6}\s+(.+?)\s*#*\s*$")
FENCE = re.compile(r"^\s*(`{3,}|~{3,})")
SOURCE = re.compile(
    r"(?m)^(      url: https://github\.com/Astute4185/MHI-AC-Ctrl-ESPHome_ESP-IDF\n"
    r"      ref: )([^\s#]+)$"
)
TAG = re.compile(r"v\d+\.\d+\.\d+")


def prose_lines(text):
    fence = None
    for number, line in enumerate(text.splitlines(), 1):
        match = FENCE.match(line)
        if match:
            marker = match.group(1)
            if fence is None:
                fence = marker
            elif marker[0] == fence[0] and len(marker) >= len(fence):
                fence = None
            continue
        if fence is None:
            yield number, line


def anchors(path):
    found = set()
    counts = {}
    for _, line in prose_lines(path.read_text(encoding="utf-8")):
        match = HEADING.match(line)
        if not match:
            continue
        title = match.group(1).lower()
        base = re.sub(r"[^\w\- ]", "", title).replace(" ", "-")
        count = counts.get(base, 0)
        counts[base] = count + 1
        candidate = base if not count else f"{base}-{count}"
        while candidate in found:
            count += 1
            candidate = f"{base}-{count}"
        found.add(candidate)
    return found


def markdown_files(root):
    files = list(root.glob("*.md"))
    for folder in ("docs", "UniversalAircoController", "scripts", ".github"):
        files.extend((root / folder).rglob("*.md"))
    return sorted(files)


def check_links(root):
    errors = []
    checked = 0
    cache = {}
    for source in markdown_files(root):
        for number, line in prose_lines(source.read_text(encoding="utf-8")):
            for match in LINK.finditer(line):
                raw = match.group(1).strip("<>")
                url = urlsplit(raw)
                if url.scheme or url.netloc:
                    continue
                checked += 1
                relative = unquote(url.path)
                target = (source.parent / relative).resolve() if relative else source
                location = f"{source.relative_to(root)}:{number}: {raw}"
                if not target.is_relative_to(root) or not target.exists():
                    errors.append(f"{location}: missing or outside repository")
                elif url.fragment and target.suffix.lower() == ".md":
                    if target not in cache:
                        cache[target] = anchors(target)
                    if unquote(url.fragment) not in cache[target]:
                        errors.append(f"{location}: heading not found")
    return checked, errors


def source_files(root):
    return [root / "README.md", root / "docs/INSTALLATION.md", *sorted((root / "examples").glob("*.yaml"))]


def check_refs(root, release_ref=None, pin=False):
    errors = []
    updates = []
    for path in source_files(root):
        text = path.read_text(encoding="utf-8")
        matches = SOURCE.findall(text)
        if len(matches) != 1:
            errors.append(f"{path.relative_to(root)}: expected exactly one project source reference")
            continue
        ref = matches[0][1]
        if ref != "master" and not TAG.fullmatch(ref):
            errors.append(f"{path.relative_to(root)}: unexpected source ref {ref}")
        elif pin:
            updates.append((path, SOURCE.sub(lambda m: m.group(1) + release_ref, text)))
        elif release_ref and ref != release_ref:
            errors.append(f"{path.relative_to(root)}: expected {release_ref}, found {ref}")
    if pin and not errors:
        for path, text in updates:
            path.write_text(text, encoding="utf-8")
    return errors


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--release-ref", help="Require all example refs to match a stable release tag")
    group.add_argument("--pin-tag", help="Update example refs before creating the release tag")
    args = parser.parse_args()
    ref = args.release_ref or args.pin_tag
    if ref and not TAG.fullmatch(ref):
        parser.error("release tag must have the form vMAJOR.MINOR.PATCH")
    count, errors = check_links(ROOT)
    if not errors:
        errors.extend(check_refs(ROOT, ref, pin=bool(args.pin_tag)))
    if errors:
        print("\n".join(errors), file=sys.stderr)
        return 1
    print(f"Documentation checks passed ({count} local links, {len(source_files(ROOT))} source references)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
