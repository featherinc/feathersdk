#!/usr/bin/env python3
"""Write versions.html and versions.json at the featherdocs_v1 repo root.

Called by publish_to_featherdocs.sh after rsync, against the local
featherdocs_v1 clone (not the Sphinx _build directory).

versions.html is a human-readable index of every published version folder.
versions.json is the same data in machine-readable form, fetched by the
client-side version-dropdown.js to populate the in-page version switcher.
"""
from __future__ import annotations

import html
import json
import re
import sys
from pathlib import Path

_SEMVER_DIR = re.compile(r"^\d+\.\d+\.\d+$")


def _semver_key(s: str) -> tuple[int, int, int]:
    return tuple(map(int, s.split(".")))  # type: ignore[return-value]


def main() -> None:
    if len(sys.argv) != 3:
        print(
            "Usage: generate_versions_html.py <current-version> <featherdocs-root>",
            file=sys.stderr,
        )
        sys.exit(2)
    current, root_s = sys.argv[1], sys.argv[2]
    root = Path(root_s)
    if not root.is_dir():
        print(f"error: featherdocs root not found: {root}", file=sys.stderr)
        sys.exit(2)
    versions = sorted(
        (d.name for d in root.iterdir() if d.is_dir() and _SEMVER_DIR.match(d.name)),
        key=_semver_key,
        reverse=True,
    )

    # versions.json -- consumed by version-dropdown.js
    payload = {
        "current": current,
        "versions": [{"version": v} for v in versions],
    }
    (root / "versions.json").write_text(
        json.dumps(payload, indent=2) + "\n", encoding="utf-8"
    )

    # versions.html -- standalone human-readable list
    lines = [
        "<!DOCTYPE html>",
        '<html lang="en">',
        "<head>",
        '  <meta charset="utf-8">',
        '  <meta name="viewport" content="width=device-width, initial-scale=1">',
        "  <title>Feather SDK docs — all versions</title>",
        "  <style>body{font-family:system-ui,sans-serif;max-width:40rem;margin:2rem auto;padding:0 1rem}a{color:#0366d6}</style>",
        "</head>",
        "<body>",
        "  <h1>Feather SDK documentation</h1>",
        '  <p>Browse a specific release or open the <a href="./">latest docs</a> (main site).</p>',
        '  <p><a href="./changelog.html">View changelog (latest)</a></p>',
        "  <h2>Released versions</h2>",
        "  <ul>",
    ]
    for v in versions:
        label = html.escape(v)
        extra = " (this build)" if v == current else ""
        lines.append(f'    <li><a href="./{label}/">{label}</a>{html.escape(extra)}</li>')
    if not versions:
        lines.append("    <li>No version folders yet.</li>")
    lines += [
        "  </ul>",
        "</body>",
        "</html>",
        "",
    ]
    (root / "versions.html").write_text("\n".join(lines), encoding="utf-8")


if __name__ == "__main__":
    main()
