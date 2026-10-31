"""rospider.urdf -> USD (Isaac Sim 5.1, headless)

실행:
    source env_isaacsim51/bin/activate
    OMNI_KIT_ACCEPT_EULA=YES python scripts/import_urdf.py

옵션은 GUI의 'Moveable Base' + 'Ignore Mimic'과 같게 맞춤.
merge_fixed_joints는 꺼야 depth_cam_frame, end_effector_link 같은 고정 링크가 prim으로 남는다.
"""
import os
import sys

import argparse

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_ap = argparse.ArgumentParser()
# 실물 질량(3.2kg) 버전: --urdf rospider_mass.urdf --out usd51/rospider_mass.usd
# (rospider_mass.urdf는 scripts/make_mass_urdf.py로 만든다)
_ap.add_argument("--urdf", default=os.path.join(ROOT, "rospider.urdf"))
_ap.add_argument("--out", default=os.path.join(ROOT, "usd51", "rospider.usd"))
_args = _ap.parse_args()
URDF = os.path.abspath(_args.urdf)
OUT = os.path.abspath(_args.out)

from isaacsim import SimulationApp

app = SimulationApp({"headless": True})

import omni.kit.commands
from pxr import Usd, UsdPhysics

_, cfg = omni.kit.commands.execute("URDFCreateImportConfig")
cfg.set_merge_fixed_joints(False)
cfg.set_fix_base(False)          # Moveable Base
cfg.set_parse_mimic(False)       # Ignore Mimic
cfg.set_import_inertia_tensor(True)
cfg.set_convex_decomp(False)
cfg.set_self_collision(False)
cfg.set_distance_scale(1.0)
cfg.set_make_default_prim(True)
cfg.set_create_physics_scene(False)

os.makedirs(os.path.dirname(OUT), exist_ok=True)
ok, prim_path = omni.kit.commands.execute(
    "URDFParseAndImportFile", urdf_path=URDF, import_config=cfg, dest_path=OUT
)
print("IMPORT ok:", ok, "prim:", prim_path, "->", OUT, flush=True)

stage = Usd.Stage.Open(OUT)

# URDF에서 질량이 0인 프레임 링크(end_effector_link, depth_cam_frame, lidar_frame, base_footprint)는
# PhysX가 1kg씩으로 채운다. 팔 끝에 2kg이 붙는 셈이라 팔이 처지고 로봇이 뒤집힌다. 아주 작은 값으로 고정.
FRAME_MASS = 1e-4
fixed_mass = []
for p in Usd.PrimRange(stage.GetPseudoRoot()):
    if p.HasAPI(UsdPhysics.RigidBodyAPI):
        m = UsdPhysics.MassAPI(p)
        if not m.GetMassAttr().Get():
            UsdPhysics.MassAPI.Apply(p).CreateMassAttr(FRAME_MASS)
            m.CreateDiagonalInertiaAttr((1e-8, 1e-8, 1e-8))
            fixed_mass.append(p.GetName())
stage.GetRootLayer().Save()
print("IMPORT zero-mass links set to", FRAME_MASS, "kg:", fixed_mass, flush=True)
print("IMPORT defaultPrim:", stage.GetDefaultPrim().GetPath(), flush=True)
rev, fixed, roots, bodies = [], [], [], 0
want = {}
for p in Usd.PrimRange(stage.GetPseudoRoot(), Usd.TraverseInstanceProxies()):
    if p.HasAPI(UsdPhysics.ArticulationRootAPI):
        roots.append(str(p.GetPath()))
    if p.IsA(UsdPhysics.RevoluteJoint):
        rev.append(p.GetName())
    elif p.IsA(UsdPhysics.FixedJoint):
        j = UsdPhysics.FixedJoint(p)
        fixed.append((p.GetName(), [str(t) for t in j.GetBody0Rel().GetTargets()]))
    if p.HasAPI(UsdPhysics.RigidBodyAPI):
        bodies += 1
    if p.GetName() in ("depth_cam_frame", "end_effector_link", "link5", "base_footprint", "base_link"):
        want.setdefault(p.GetName(), []).append((str(p.GetPath()), p.GetTypeName(), p.HasAPI(UsdPhysics.RigidBodyAPI)))
print("IMPORT articulation roots:", roots, flush=True)
print("IMPORT revolute joints:", len(rev), sorted(rev), flush=True)
print("IMPORT fixed joints with empty body0 (world anchor):", [n for n, b in fixed if not b], flush=True)
print("IMPORT rigid bodies:", bodies, flush=True)
for k, v in want.items():
    print("IMPORT prim", k, v, flush=True)
app.close()
