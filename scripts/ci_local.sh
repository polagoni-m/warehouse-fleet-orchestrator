#!/usr/bin/env bash
# Local equivalent of .github/workflows/ci.yml. Must pass before every commit.
#   scripts/ci_local.sh            (uses ./.venv if present)
set -euo pipefail
cd "$(dirname "$0")/.."
PY="${PYTHON:-$PWD/.venv/bin/python}"
CLANG_FORMAT="${CLANG_FORMAT:-$(command -v clang-format-18 || command -v clang-format)}"
JOBS="${JOBS:-4}"

echo "== clang-format ($("$CLANG_FORMAT" --version | head -1))"
mapfile -t CXX_FILES < <(git ls-files -co --exclude-standard 'cpp/*.cpp' 'cpp/*.hpp')
"$CLANG_FORMAT" --dry-run --Werror "${CXX_FILES[@]}"

echo "== ruff"
"$PY" -m ruff check python benchmarks
"$PY" -m ruff format --check python benchmarks

echo "== build (Release, -Werror)"
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DWFO_WERROR=ON \
  -DPython_EXECUTABLE="$PY" -Dpybind11_DIR="$("$PY" -m pybind11 --cmakedir)" >/dev/null
cmake --build build -j"$JOBS"

echo "== gtest"
ctest --test-dir build --output-on-failure -j"$JOBS"

echo "== pytest"
"$PY" -m pytest -q

echo "== benchmark smoke test"
TMP_OUT="$(mktemp -d)"
trap 'rm -rf "$TMP_OUT"' EXIT
PYTHONPATH=python:benchmarks "$PY" benchmarks/one_shot.py --out "$TMP_OUT" --instances 2 --agents 5 10 \
  --time-limit 2 --workers 2 >/dev/null
PYTHONPATH=python:benchmarks "$PY" benchmarks/lifelong.py --out "$TMP_OUT" --steps 100 --seeds 1 --workers 2 >/dev/null
PYTHONPATH=python:benchmarks "$PY" benchmarks/report.py --out "$TMP_OUT" --no-plots >/dev/null
echo "ci_local: all green"
