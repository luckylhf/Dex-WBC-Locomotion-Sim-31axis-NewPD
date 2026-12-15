#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "$0")"
mkdir -p .work/tmp
export TMPDIR="$PWD/.work/tmp" PYTHONDONTWRITEBYTECODE=1 PIP_DISABLE_PIP_VERSION_CHECK=1
python="${NEWPD_BOOTSTRAP_PYTHON:-python3.11}"
"$python" -c 'import sys; assert sys.version_info[:2] == (3, 11), "Python 3.11 required"'
case "$(uname -s)-$(uname -m)" in
  Darwin-arm64) wheels="$PWD/packages/macos-arm64" ;;
  Linux-x86_64)
    archive=Dex-WBC-Locomotion-Sim-Linux-x86_64-Py311-wheels.tar.zst
    (cd packages && sha256sum -c "$archive.sha256")
    tar --zstd -xf "packages/$archive" -C .work
    wheels="$PWD/.work/wheels" ;;
  *) echo 'Requires macOS arm64 or Linux x86_64' >&2; exit 1 ;;
esac
"$python" -m venv .venv
.venv/bin/python -m pip install --isolated --no-cache-dir --no-index --find-links "$wheels" -r requirements.txt
.venv/bin/python -m pip check
