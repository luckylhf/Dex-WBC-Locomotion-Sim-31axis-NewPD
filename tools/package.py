"""Rebuild the self-contained NewPD archive and SHA-256 manifests."""
import hashlib
import json
from pathlib import Path
import subprocess
import tarfile
import tempfile

ROOT = Path(__file__).resolve().parents[1]
CONTENTS = (
    'README.md', 'install.sh', 'run.sh', 'requirements.txt', 'gait.py', 'command.py',
    'Dex-RL-31axis/Deploy_Tienkung/deploy.md', 'ros_ws', 'ros_sim', 'terrain', 'bundle', 'dex_mimic',
    'realtime', 'tools', 'release', 'licenses', 'packages',
    'verification/gbtc_64.npz', 'verification/straight/RESULTS.md',
    'verification/straight/hand_q0_speeds.json', 'verification/straight/transfer_60s.json',
)
NAME = 'Dex-WBC-Locomotion-Sim-31axis-NewPD-100K'


def checksum(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def main():
    from tools.compile_model import ensure_model
    ensure_model(ROOT)
    expected = json.loads((ROOT / 'bundle/contract.json').read_text())['compiled_model_sha256']
    with (ROOT / 'packages/model-100000.mjb.zst').open('rb') as archive:
        with subprocess.Popen(['zstd', '-qdc'], stdin=archive, stdout=subprocess.PIPE) as proc:
            recovered = hashlib.file_digest(proc.stdout, 'sha256').hexdigest()
            if proc.wait() or recovered != expected:
                raise ValueError('The MJB recovery archive differs from the 100K deployment contract')
    files = []
    for name in CONTENTS:
        item = ROOT / name
        if not item.exists():
            raise FileNotFoundError(item)
        files.extend(p for p in (item.rglob('*') if item.is_dir() else [item]) if p.is_file()
                     and p != ROOT / 'dex_mimic/deployment/dex_rl_ankle.py'
                     and not any(k.startswith('.') or k == '__pycache__' for k in p.relative_to(ROOT).parts))
    files.sort()
    manifest = ROOT / 'SHA256SUMS'
    listing = ''.join(f'{checksum(p)}  {p.relative_to(ROOT).as_posix()}\n' for p in files)
    dist = ROOT / 'dist'
    dist.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=dist) as temp:
        staging = Path(temp)
        staged_manifest = staging / 'SHA256SUMS'
        staged_manifest.write_text(listing)
        archive = staging / f'{NAME}.tar.zst'
        with archive.open('wb') as output, subprocess.Popen(
            ['zstd', '-q', '-T2', '-5', '-c'], stdin=subprocess.PIPE, stdout=output,
        ) as compressor:
            try:
                with tarfile.open(mode='w|', fileobj=compressor.stdin) as tf:
                    for p in files:
                        tf.add(p, arcname=f'{NAME}/{p.relative_to(ROOT).as_posix()}', recursive=False)
                    tf.add(staged_manifest, arcname=f'{NAME}/SHA256SUMS')
            finally:
                compressor.stdin.close()
            if compressor.wait() != 0:
                raise RuntimeError('zstd compression failed')
        sidecar = staging / (archive.name + '.sha256')
        sidecar.write_text(f'{checksum(archive)}  {archive.name}\n')
        staged_manifest.replace(manifest)
        archive.replace(dist / archive.name)
        sidecar.replace(dist / sidecar.name)
        print(dist / archive.name)


if __name__ == '__main__':
    main()
