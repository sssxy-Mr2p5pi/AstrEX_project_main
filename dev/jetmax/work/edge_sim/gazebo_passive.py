"""Configure the worker-private native solver for the canonical JetMax MJCF."""
import ctypes
from functools import lru_cache
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import xml.etree.ElementTree as ET


@lru_cache(maxsize=1)
def configure(assets, prefix=None):
    work = Path(os.environ.get("ASTREX_EDGE_WORK", Path(__file__).resolve().parents[1]))
    tree = ET.parse(assets / "jetmax.xml")
    joints = {j.get("name"): float(j.get("armature", 0)) for j in tree.findall(".//worldbody//joint")}
    gears = {eq.get("joint1") for eq in tree.findall("equality/joint")}
    own_inertias = {joints[name] for name in gears}
    if (len(own_inertias) != 1 or any(v for name, v in joints.items() if name not in gears)
            or not all(math.isfinite(v) and v > 0 for v in own_inertias)):
        raise ValueError("this JetMax interface expects equal reflected inertia on the physical gear followers")
    geom = tree.find("default/geom")
    # MuJoCo defaults apply when these attributes are absent in the canonical source file.
    ref = tuple(map(float, geom.get("solref", ".02 1").split()))
    imp = tuple(map(float, geom.get("solimp", ".9 .95 .001 .5 2").split()))
    if (len(ref) != 2 or min(ref) <= 0 or len(imp) != 5 or not 0 < imp[0] <= imp[1] < 1
            or imp[2] <= 0 or not 0 < imp[3] < 1 or imp[4] < 1):
        raise ValueError("unsupported JetMax contact law")
    if (geom.get("condim", "3") != "3" or
            any(k in g.attrib for g in tree.findall(".//geom") if g is not geom for k in ("solref", "solimp", "condim"))):
        raise ValueError("this JetMax model requires a uniform normal and two tangential contact directions")
    prefix = Path(prefix) if prefix is not None else Path(os.getenv("ASTREX_EDGE_BULLET_PREFIX", work / "generated" / "edge_bullet"))
    meta = json.loads((prefix / "build.json").read_text())
    library = prefix / "libBulletDynamics.so.3.24"
    if (sha256(library.read_bytes()).hexdigest() != meta["library_sha256"] or
            sha256(Path(__file__).with_name("jetmax-bullet-3.24.patch").read_bytes()).hexdigest() != meta["patch_sha256"]):
        raise ValueError("private Bullet build differs from the edge solver sources")
    handle = ctypes.CDLL(str(library.resolve()), mode=ctypes.RTLD_GLOBAL)
    # Gazebo links this SONAME. Refuse startup if another copy already won resolution.
    selected = ctypes.CDLL(library.name)
    setup = selected.astrex_jetmax_passive_v1
    if ctypes.cast(setup, ctypes.c_void_p).value != ctypes.cast(handle.astrex_jetmax_passive_v1, ctypes.c_void_p).value:
        raise RuntimeError("Gazebo has already loaded a different Bullet library")
    setup.argtypes = [ctypes.c_double] * 8
    setup.restype = None
    inertia = own_inertias.pop()
    setup(inertia, *ref, *imp)
    return {"source_sha256": meta["source_sha256"], "patch_sha256": meta["patch_sha256"],
            "library_sha256": meta["library_sha256"], "followers": sorted(gears),
            "armature_kg_m2": inertia, "solref": ref, "solimp": imp, "condim": 3}


def build_world(work, assets, case, hz, path, *, fixed_wrist=False, solver_prefix=None):
    from gazebo_fixed_scene import build_world as build_source_world
    configure(assets, solver_prefix)
    build_source_world(work, assets, case, hz, path, fixed_wrist=fixed_wrist)
    sdf = ET.parse(path)
    # Bullet's default spinning coefficient is 1. A MuJoCo condim=3 contact has no spin row.
    for friction in sdf.findall(".//collision/surface/friction"):
        ET.SubElement(ET.SubElement(friction, "torsional"), "coefficient").text = "0"
    sdf.write(path, encoding="utf-8", xml_declaration=True)
