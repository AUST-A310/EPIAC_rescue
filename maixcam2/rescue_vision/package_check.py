"""Verify the extracted app against its build manifest, including any field models and maps."""

import json
from hashlib import sha256
from pathlib import Path


def verify(root):
    manifest = json.loads((root / "release.json").read_text())
    bad = []
    for name, expected in manifest["sha256"].items():
        path = (root / name).resolve()
        if not path.is_relative_to(root.resolve()):
            raise ValueError("invalid manifest path")
        if not path.is_file() or sha256(path.read_bytes()).hexdigest() != expected:
            bad.append(name)
    return {
        "revision": manifest["revision"],
        "checked": len(manifest["sha256"]),
        "mismatches": bad,
    }


if __name__ == "__main__":
    report = verify(Path(__file__).resolve().parents[1])
    print(json.dumps(report, indent=2))
    raise SystemExit(1 if report["mismatches"] else 0)
