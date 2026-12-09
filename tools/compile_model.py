"""Materialize the exact deployment MJB or compile an independent MJCF model."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def digest(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def ensure_model(root=ROOT):
    bundle = root / 'bundle'
    expected = json.loads((bundle / 'contract.json').read_text())['compiled_model_sha256']
    target = bundle / 'model.mjb'
    if target.is_file() and digest(target) == expected:
        return target
    archive = root / 'packages/model-100000.mjb.zst'
    with tempfile.TemporaryDirectory(prefix='.restore-', dir=bundle) as tmp:
        copy = Path(tmp) / target.name
        with archive.open('rb') as source, copy.open('wb') as stream:
            subprocess.run(['zstd', '-qdc'], stdin=source, stdout=stream, check=True)
        if digest(copy) != expected:
            raise ValueError('Restored MJB does not match the frozen 100K contract')
        os.replace(copy, target)
    print('Restored frozen 100K MJB and verified SHA-256')
    return target


def compile_xml(output):
    import mujoco as mj
    from gait import contract
    from tools.box_scene import scene
    from tools.verify_model import verify_physics

    if output.resolve() == (ROOT / 'bundle/model.mjb').resolve() or output.exists():
        raise FileExistsError('Choose a new output file outside the deployment MJB path')
    if mj.__version__ != contract['mujoco_version']:
        raise ValueError(f"Expected MuJoCo {contract['mujoco_version']}")
    model = scene(contract).compile()
    model.opt.timestep = contract['physics_dt']
    model.opt.integrator = mj.mjtIntegrator.mjINT_IMPLICITFAST
    model.opt.cone = mj.mjtCone.mjCONE_PYRAMIDAL
    model.opt.solver = mj.mjtSolver.mjSOL_NEWTON
    model.opt.iterations = 100
    model.opt.ls_iterations = 50
    model.opt.tolerance = 1e-6
    model.opt.ccd_iterations = 35
    model.geom_friction[:, 0] = contract['nominal_sliding_friction']
    verify_physics(model, contract)
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=output.parent) as temp:
        staging = Path(temp) / 'candidate.mjb'
        mj.mj_saveModel(model, str(staging))
        verify_physics(mj.MjModel.from_binary_path(str(staging)), contract)
        os.link(staging, output)
    print(f'MJCF compiled to {output} (SHA-256 {digest(output)})')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--from-xml', type=Path, metavar='NEW_FILE.mjb',
                        help='Compile robot assets to a separate MJB using local MuJoCo')
    args = parser.parse_args()
    if args.from_xml is None:
        print(ensure_model())
    else:
        compile_xml(args.from_xml)


if __name__ == '__main__':
    main()
