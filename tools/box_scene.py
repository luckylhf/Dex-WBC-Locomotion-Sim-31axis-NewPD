"""Assemble NewPD scenes and verify the robot against the frozen 100K MJB."""
import hashlib
import mujoco as mj
import numpy as np
from gait import bundle, contract

SCENE = """<mujoco model="mjlab scene">
  <visual>
    <headlight diffuse="0.6 0.6 0.6" ambient="0.3 0.3 0.3" specular="0 0 0"/>
    <rgba force="1 0 0 1" haze="0.15 0.25 0.35 1"/>
    <global azimuth="135" elevation="-25" offwidth="1920" offheight="1080"/>
    <map force="0.005"/>
    <scale forcewidth="0.25" contactwidth="0.4" contactheight="0.15" framelength="5.0" framewidth="0.3"/>
    <quality shadowsize="8192"/>
  </visual>
  <statistic meansize="0.03"/>
</mujoco>"""
FLOOR = """<mujoco>
  <asset>
    <texture type="2d" name="groundplane" builtin="checker" mark="edge"
             rgb1="0.2 0.3 0.4" rgb2="0.1 0.2 0.3" markrgb="0.8 0.8 0.8" width="300" height="300"/>
    <material name="groundplane" texture="groundplane" texuniform="true" texrepeat="4 4" reflectance="0.2"/>
  </asset>
  <worldbody>
    <light name="sun" pos="0 0 1.5" dir="0 0 -1" type="directional"/>
    <body name="terrain"><geom name="terrain" size="0 0 0.01" type="plane" material="groundplane"/></body>
  </worldbody>
</mujoco>"""
GRIPS = [[-.157, .182, -.065], [-.157, -.182, -.065]]
SIDES = "lr"


def scene(contract):
    assets = bundle / "robot_assets"
    xml = assets / "mjcf/dex_31.xml"
    if hashlib.sha256(xml.read_bytes()).hexdigest() != contract["model_sha256"]:
        raise ValueError("MJCF differs from the NewPD 100K contract")
    robot = mj.MjSpec.from_file(str(xml))
    for sensor in list(robot.sensors):
        if sensor.name.endswith("_joint_torque"):
            robot.delete(sensor)
    for item in list(robot.actuators) + list(robot.worldbody.geoms):
        robot.delete(item)

    names = contract["joint_names"]
    joint_order = [joint.name for joint in robot.joints
                   if joint.type != mj.mjtJoint.mjJNT_FREE]
    if joint_order != names:
        raise RuntimeError("Unexpected compiled joint order")
    for i, (name, kp, kd, n) in enumerate(zip(names, contract["kp"], contract["kd"], contract["effort_limits"], strict=True)):
        n = float(n)
        j = robot.joint(name)
        motor = robot.add_actuator(name=name, target=name)
        motor.trntype = mj.mjtTrn.mjTRN_JOINT
        motor.dyntype = mj.mjtDyn.mjDYN_NONE
        motor.gaintype = mj.mjtGain.mjGAIN_FIXED
        motor.biastype = mj.mjtBias.mjBIAS_AFFINE
        motor.gainprm[0] = kp
        motor.biasprm[1] = -kp
        motor.biasprm[2] = -kd
        motor.inheritrange = 0.
        motor.ctrllimited = False
        motor.forcelimited = True
        motor.forcerange[:] = [-n, n]
        delta = n / kp
        motor.ctrlrange[:] = [j.range[0]-delta, j.range[1]+delta]
        j.armature = contract["armature"][i]
        j.frictionloss = contract["frictionloss"][i]
        j.damping[0] = contract["viscous_damping"][i]

    # The 100K evaluation uses a 10 ms contact time constant on the seven
    # capsules per foot. Other geoms inherit the settings in the robot MJCF.
    for side in SIDES:
        for index in range(7):
            robot.geom(f"ankle_roll_{side}_link_collision_{index}").solref = [.010, 1.]
    spec = mj.MjSpec.from_string(SCENE)
    spec.attach(mj.MjSpec.from_string(FLOOR), prefix="", frame=spec.worldbody.add_frame())
    spec.attach(robot, prefix="robot/", frame=spec.worldbody.add_frame())
    q = contract["default_q"]
    spec.add_key(name="init_state", qpos=[0.,0.,.97,1.,0.,0.,0.,*q], ctrl=q)
    return spec


def add_box(spec, preset):
    box = spec.worldbody.add_body(name="carry/box")
    box.add_freejoint(name="carry/free")
    hx, hy, hz, h = .145, .175, .095, .007
    walls = [("bottom",[0,0,-hz+h],[hx,hy,h]),
             ("front",[hx-h,0,0],[h,hy,hz]),("back",[-hx+h,0,0],[h,hy,hz]),
             ("left",[0,hy-h,0],[hx-2*h,h,hz]),("right",[0,-hy+h,0],[hx-2*h,h,hz])]
    vol = sum(np.prod(size) for _,_,size in walls)
    for name,pos,size in walls:
        box.add_geom(name=f"carry/{name}", type=mj.mjtGeom.mjGEOM_BOX, pos=pos, size=size,
                     mass=preset["shell_kg"]*np.prod(size)/vol, rgba=[.62,.43,.24,1.],
                     contype=1, conaffinity=1)
    if preset["added_kg"] > 0:
        for side, grip in zip(SIDES, GRIPS):
            box.add_geom(name=f"carry/wrist_load_{side}", type=mj.mjtGeom.mjGEOM_SPHERE,
                         pos=grip, size=[.008], mass=.5*preset["added_kg"], rgba=[0,0,0,0],
                         contype=0, conaffinity=0)
    if preset.get("content_kg", 0.) > 0.:
        inner = np.array([hx-h, hy-h])
        half = min(hz-h, .03)
        box.add_geom(name="carry/content", type=mj.mjtGeom.mjGEOM_BOX,
                     pos=[0., 0., -hz+h+half], size=[*inner, half],
                     mass=preset["content_kg"], rgba=[.32,.34,.38,1.],
                     contype=0, conaffinity=0)
    for i,(side, word) in enumerate(zip(SIDES, ("left", "right"))):
        hand, grip, wrist = (f"carry/{label}_{side}" for label in ("hand", "box", "wrench"))
        tcp = f"robot/{word}_tcp_link"
        roll = f"robot/wrist_roll_{side}_link"
        spec.body(tcp).add_site(name=hand, pos=[0,0,0], quat=preset["orientations"][i],
                                size=[.012], rgba=[.10,.75,.81,1])
        box.add_site(name=grip, pos=GRIPS[i], size=[.010], rgba=[.1,.75,.81,.7])
        spec.body(roll).add_site(name=wrist, size=[.003], rgba=[.1,.75,.81,0.])
        spec.add_equality(name=f"carry/grip_{side}", type=mj.mjtEq.mjEQ_WELD,
                          objtype=mj.mjtObj.mjOBJ_SITE, name1=hand, name2=grip,
                          solref=[preset["solref_s"],1.])
        for kind, sensor_type in (("force",mj.mjtSensor.mjSENS_FORCE),("torque",mj.mjtSensor.mjSENS_TORQUE)):
            spec.add_sensor(name=f"carry/{kind}_{side}", type=sensor_type,
                            objtype=mj.mjtObj.mjOBJ_SITE, objname=wrist)
        for link in (tcp,roll):
            spec.add_exclude(bodyname1="carry/box", bodyname2=link)



def compile_scene(original, spec, *, box=False):
    model = spec.compile()
    for option in ('timestep', 'integrator', 'cone', 'solver', 'iterations', 'ls_iterations',
                   'tolerance', 'ccd_iterations', 'impratio', 'gravity', 'enableflags', 'disableflags'):
        setattr(model.opt, option, getattr(original.opt, option))
    # Terrain obstacles have their own surface friction. MuJoCo may reorder
    # world geoms ahead of the robot, so identify all frozen geoms by name.
    geom_ids = [model.geom(original.geom(i).name).id for i in range(original.ngeom)]
    model.geom_friction[slice(None) if box else geom_ids, 0] = contract['nominal_sliding_friction']
    for field in ('body_mass', 'body_ipos', 'body_inertia', 'jnt_range', 'jnt_axis', 'dof_damping',
                  'dof_frictionloss', 'dof_armature', 'actuator_gainprm', 'actuator_biasprm',
                  'actuator_forcerange', 'actuator_ctrlrange', 'geom_pos', 'geom_quat', 'geom_size',
                  'geom_contype', 'geom_conaffinity', 'geom_solref', 'geom_solimp', 'geom_friction'):
        old, new = getattr(original, field), getattr(model, field)
        actual = new[geom_ids] if field.startswith('geom_') else new[:len(old)]
        if not np.allclose(old, actual, rtol=1.e-10, atol=1.e-12):
            raise ValueError(f'Scene robot differs from 100K in {field}')
    return model


def build(preset):
    original = mj.MjModel.from_binary_path(str(bundle / 'model.mjb'))
    spec = scene(contract)
    add_box(spec, preset)
    return compile_scene(original, spec, box=True)
