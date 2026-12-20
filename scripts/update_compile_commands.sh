#!/usr/bin/env bash
set -eo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd -- "$repo_root"

source /opt/ros/jazzy/setup.bash

# Limit concurrent compiler jobs on the Ubuntu VM. Callers can override this.
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-1}"
export MAKEFLAGS="${MAKEFLAGS:--j$CMAKE_BUILD_PARALLEL_LEVEL}"

# Share the workspace defaults and database with a regular colcon build.
colcon build

# Include newly created files even before they are added to Git.
python3 - <<'PYTHON'
import json
from pathlib import Path

database = Path("build/compile_commands.json")
commands = json.loads(database.read_text())
indexed = {(Path(row["directory"]) / row["file"]).resolve() for row in commands}
sources = {p for p in Path("src").rglob("*") if p.suffix in {".cpp", ".cc", ".cxx"}}
missing = sorted(str(p) for p in sources if p.resolve() not in indexed)
if missing:
    raise SystemExit("Missing compile commands (check CMake targets and colcon defaults):\n" +
                     "\n".join(missing))
print(f"{database}: all {len(sources)} C++ source files covered")
PYTHON
