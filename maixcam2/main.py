"""MaixVision / on-device launcher. With no CLI arguments use the bundled launch.json."""

import json
from datetime import datetime
import os
from pathlib import Path
import sys
from rescue_vision.cli import main

if __name__ == "__main__":
    if sys.argv[1:]:
        main(sys.argv[1:])
    else:
        os.chdir(Path(__file__).resolve().parent)
        tag = datetime.now().strftime("%Y%m%d-%H%M%S-%f")
        args = json.loads(Path("launch.json").read_text())["args"]
        main([v.replace("{run}", tag) for v in args])
