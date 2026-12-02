#!/bin/bash
# py.sh - run the project's Python (the uavx venv) from the repo root, with the repo on the path.
# For headless rounds: the allow list covers "bash tools/*", not the venv path itself.
#   bash tools/t9loop/py.sh -m mission.tools.t9_why --seed 85
#   bash tools/t9loop/py.sh -m pytest -q mission/tests
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"; cd "$REPO"
PYTHONPATH=. exec "$HOME/.venvs/uavx/bin/python" "$@"
