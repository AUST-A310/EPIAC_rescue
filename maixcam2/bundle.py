"""Assemble an offline MaixCAM2 application with the matching C-board Python SDK sources."""

import argparse
from pathlib import Path
from zipfile import ZipFile, ZipInfo, ZIP_DEFLATED


def build(output):
    root = Path(__file__).resolve().parent
    app = [root / n for n in ("main.py", "launch.json", "README.md")]
    for name, pattern in (
        ("rescue_vision", "*.py"),
        ("docs", "*.md"),
        ("training", "*.py"),
        ("training", "requirements.txt"),
        ("config", "*.json"),
    ):
        app.extend(sorted((root / name).glob(pattern)))
    app.append(root / "examples/replay/generate.py")
    sdk = sorted((root.parent / "firmware/cboard/host").glob("*.py"))
    if not any(p.name == "delivery.py" for p in sdk):
        raise ValueError("matching C-board SDK with delivery support is required")
    entries = {str(p.relative_to(root)): p for p in app}
    entries.update({"rescue_cboard/" + p.name: p for p in sdk})
    output.parent.mkdir(parents=True, exist_ok=True)
    # Stable archive metadata keeps developer paths and build timestamps out of the release.
    with output.open("xb") as stream:
        try:
            with ZipFile(stream, "w") as bundle:
                for name, source in sorted(entries.items()):
                    item = ZipInfo("rescue-maixcam2/" + name)
                    item.create_system = 3
                    item.external_attr = 0o100644 << 16
                    item.compress_type = ZIP_DEFLATED
                    bundle.writestr(item, source.read_bytes())
        except BaseException:
            output.unlink()
            raise
    return output


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    print(build(p.parse_args().output))
