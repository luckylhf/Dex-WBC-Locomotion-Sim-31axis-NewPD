#!/usr/bin/env bash
set -euo pipefail
root="$(cd -- "$(dirname -- "$0")" && pwd -P)"
cd "$root"
export PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1 PYTHONPATH="$root"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 DEX_EVALUATION_PROFILE=jump_tracking_v2
mkdir -p "$root/.work/tmp"
export TMPDIR="$root/.work/tmp"
python="$root/.venv/bin/python"
mode="${1:-help}"
case "$mode" in
  verify|live|omni|terrain-view|terrain-train|terrain-eval|keyboard|carry)
    "$python" -m tools.compile_model >/dev/null ;;
esac
case "$mode" in
  compile) shift; exec "$python" -m tools.compile_model "$@" ;;
  verify) if command -v sha256sum >/dev/null; then sha256sum --quiet -c SHA256SUMS; else shasum -a 256 --quiet -c SHA256SUMS; fi; "$python" -m tools.verify_model ;;
  live|omni)
    out="${2:?Provide a fresh output directory}"
    if [[ -e "$out" ]]; then echo "Output already exists: $out" >&2; exit 1; fi
    if [[ "$mode" == live ]]; then
      "$python" -m realtime.sim --demo --out "$out"
      "$python" -m realtime.report "$out"
      "$python" -m tools.score_live "$out"
    else
      "$python" -m realtime.omni --out "$out"
      "$python" -m realtime.omni_report "$out"
      "$python" -m tools.score_omni "$out"
      "$python" -c 'import json,sys; sys.exit(0 if json.load(open(sys.argv[1]))["passed"] else 1)' "$out/gate.json"
    fi ;;
  terrain-view)
    shift
    if [[ "$(uname -s)" == Darwin && " $* " != *" --help "* && " $* " != *" -h "* ]]; then
      python="$root/.venv/bin/mjpython"
    fi
    exec "$python" -m terrain.viewer "$@" ;;
  terrain-train|terrain-eval)
    shift
    exec "$python" -m terrain.run "${mode#terrain-}" "$@" ;;
  keyboard|carry) if [[ "$mode" == carry ]]; then module=realtime.carry_viewer; else module=realtime.hand_viewer; fi; shift; if [[ "$(uname -s)" == Darwin && " $* " != *" --headless "* ]]; then python="$root/.venv/bin/mjpython"; fi; exec "$python" -m "$module" "$@" ;;
  -h|--help|help) echo 'Usage: ./run.sh compile [--from-xml NEW_FILE.mjb] | verify | live OUT | omni OUT | keyboard [options] | carry [options] | terrain-view [options] | terrain-{train,eval} OUT [options]' ;;
  *) echo "Unknown mode: $mode" >&2; exit 2 ;;
esac
