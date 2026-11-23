"""Generate the C board's clean Git source ID, including on incremental builds."""

import argparse
import re
import subprocess
from pathlib import Path


def source_revision(root):
    try:
        status = subprocess.run(
            ["git", "diff", "--quiet", "HEAD", "--", "."],
            cwd=root,
            capture_output=True,
            check=False,
        )
        if status.returncode:
            return None
        revision = subprocess.check_output(
            ["git", "rev-parse", "--verify", "HEAD"],
            cwd=root,
            stderr=subprocess.DEVNULL,
            text=True,
        ).strip()
        return revision if re.fullmatch(r"[0-9a-f]{40}", revision) else None
    except (OSError, subprocess.CalledProcessError):
        return None


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("source", type=Path)
    p.add_argument("out", type=Path)
    args = p.parse_args()
    revision = source_revision(args.source)
    values = (
        ", ".join(f"0x{n:02x}" for n in bytes.fromhex(revision)) if revision else "0"
    )
    header = "#define RESCUE_SOURCE_BYTES {" + values + "}\n"
    if not args.out.is_file() or args.out.read_text(encoding="ascii") != header:
        args.out.write_text(header, encoding="ascii")


if __name__ == "__main__":
    main()
