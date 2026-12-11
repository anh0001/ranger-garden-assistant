"""One static lidar reading per body, explained by the study's own classifier (scratch)."""
import importlib.util, json, math, sys
from pathlib import Path
import yaml
REPO = Path(__file__).resolve().parents[2] / "src" / "ranger_sim"
sys.path.insert(0, str(REPO / "scripts"))
def load(name):
    spec = importlib.util.spec_from_file_location(name, REPO / "scripts" / f"{name}.py")
    m = importlib.util.module_from_spec(spec); sys.modules[name] = m; spec.loader.exec_module(m); return m
scan = load("handover_scan"); core = scan.core
config = load("handover_config")
tree = yaml.safe_load((REPO / "config/handover.yaml").read_text())
merged = {}
for block in tree.values():
    merged.update(block.get("ros__parameters", {}))
cfg = config.config_from_parameters(merged)
scan_cfg = scan.scan_config_from_parameters({**scan.SCAN_DEFAULTS, **{k: v for k, v in merged.items() if k in scan.SCAN_DEFAULTS}})
TURN = float(sys.argv[1]) if len(sys.argv) > 1 else 0.8
OUT = Path(__file__).resolve().parent
for f in sorted(OUT.glob("*_scan.json")):
    d = json.loads(f.read_text())
    ranges = tuple(float("inf") if r is None else r for r in d["ranges"])
    s = scan.Scan(ranges, d["angle_min"], d["angle_increment"], d["range_min"], d["range_max"])
    yaw = TURN if "turned" in f.name else 0.0
    person = core.PersonState(x=0.504, y=-0.858, facing=yaw, hand=(0.9, -0.66, 0.8), hand_extended=True, take=False, stamp_sec=0.0)
    view = scan.classify(s, (0.0, 0.0, 0.0), person, cfg, scan_cfg)
    print(f.name.replace("_scan.json", ""), d["frame_id"], view)

import math as _m
print("--- stranger points, person-centred, per reading")
for f in sorted(OUT.glob("*_scan.json")):
    d = json.loads(f.read_text())
    yaw = TURN if "turned" in f.name else 0.0
    person = core.PersonState(x=0.504, y=-0.858, facing=yaw, hand=(0.9, -0.66, 0.8), hand_extended=True, take=False, stamp_sec=0.0)
    out = []
    for i, r in enumerate(d["ranges"]):
        if r is None or not _m.isfinite(r) or r < d["range_min"]:
            continue
        a = d["angle_min"] + i * d["angle_increment"]
        p = (r * _m.cos(a), r * _m.sin(a))
        one = scan.Scan(tuple(r if j == i else float("inf") for j in range(len(d["ranges"]))), d["angle_min"], d["angle_increment"], d["range_min"], d["range_max"])
        v = scan.classify(one, (0.0, 0.0, 0.0), person, cfg, scan_cfg)
        if v.stranger:
            out.append((round(p[0] - 0.504, 2), round(p[1] + 0.858, 2)))
    print(f.name.replace("_scan.json", ""), out)
