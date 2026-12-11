"""Would the frozen scan classifier call any point of a visitor's cut a stranger? (scratch)

Every point of the mesh's cut at the scan plane is given to handover_scan.classify as a
one-ray scan from several base poses of the R054 rule 2 take, with the range moved by
-1, 0, +1 cm (the config's 3 sigma). Occlusion is ignored: an upper bound on what a scan
could return of the body.
"""
import importlib.util, math, sys
from pathlib import Path
import yaml
REPO = Path(__file__).resolve().parents[2] / "src" / "ranger_sim"
sys.path.insert(0, str(REPO / "scripts"))
def load(name, folder="scripts"):
    spec = importlib.util.spec_from_file_location(name, REPO / folder / f"{name}.py")
    m = importlib.util.module_from_spec(spec); sys.modules[name] = m; spec.loader.exec_module(m); return m
scan = load("handover_scan"); core = scan.core
config = load("handover_config")
measure = load("measure_person_mesh", "tools")
tree = yaml.safe_load((REPO / "config/handover.yaml").read_text())
merged = {}
for block in tree.values():
    merged.update(block.get("ros__parameters", {}))
cfg = config.config_from_parameters(merged)
scan_cfg = scan.scan_config_from_parameters({**scan.SCAN_DEFAULTS, **{k: v for k, v in merged.items() if k in scan.SCAN_DEFAULTS}})
PX, PY = 0.504, -0.858
BODIES = {"female": ("FemaleVisitorSit", (-0.0314, -0.0046, 0.0095)),
          "male": ("MaleVisitorSit", (-0.0311, -0.0202, 0.0257))}
# base poses of the R054 rule 2 take's log (pre-standoffs, vias, both standoffs) and the start
BASES = [(0.0, 0.0, 0.0), (0.193, -2.017, 2.094), (1.201, -2.065, 2.094), (1.051, -1.805, 2.094),
         (-0.655, -0.547, 2.094), (0.124, 0.483, -1.292), (0.205, 0.194, -1.292)]
for name, (fuel, offset) in BODIES.items():
    mesh = measure.place(measure.load_obj(REPO / f"models/third_party/{fuel}/meshes/{fuel}.obj"), offset, math.pi / 2)
    for z in (0.61, 0.62, 0.63):
        local = measure.slice_points(mesh, z, 0.01)
        for facing in (0.0, 0.4, 0.8):
            c, s = math.cos(facing), math.sin(facing)
            world = [(PX + x * c - y * s, PY + x * s + y * c) for x, y in local]
            person = core.PersonState(x=PX, y=PY, facing=facing, hand=(0.9, -0.66, 0.8), hand_extended=True, take=False, stamp_sec=0.0)
            worst = {}
            for noise in (-0.01, 0.0, 0.01):
                most = (0, 0, None)
                for base in BASES:
                    strangers = person_pts = static = 0
                    for wx, wy in world:
                        dx, dy = wx - base[0], wy - base[1]
                        r = math.hypot(dx, dy) + noise
                        one = scan.Scan((r,), math.atan2(dy, dx) - base[2], 0.0175, 0.15, 20.0)
                        v = scan.classify(one, base, person, cfg, scan_cfg)
                        strangers += v.stranger; person_pts += v.person; static += v.static
                    if strangers >= most[0]:
                        most = (strangers, person_pts, base[:2])
                worst[noise] = most
            print(f"{name:6s} z={z} facing={facing}: {len(world)} points; strangers (most over bases) "
                  + ", ".join(f"{n:+.2f} m: {w[0]} (person {w[1]}) at {w[2]}" for n, w in worst.items()))
