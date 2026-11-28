#!/usr/bin/env python3
r"""
Export a trained MaskablePPO model to the NumPy policy.npz the Gazebo baseline loads (Stage 1).

See docs/sim_handover_policy.md. In the training environment:

  PYTHONNOUSERSITE=1 ~/.venvs/handover-train/bin/python \
      src/ranger_sim/tools/export_handover_policy.py \
      ~/.ros/handover_results/stage1/train/seed0/model.zip

Writes policy.npz next to the model (or --out): the weights and biases of the
policy network (mlp_extractor.policy_net) and of action_net, the dimensions,
the slot grid, WAIT_DECISION_SEC and the run's record (run.json next to the
model: seed, commit, versions, config hashes), read by
scripts/handover_policy.py's load_weights with numpy alone:

  ros2 launch ranger_sim handover_baseline.launch.py policy_weights:=<policy.npz>   (Stage 2)

Exports only; it opens no ROS topic and commands nothing. Simulation only.
"""

import argparse
import importlib.util
import json
from pathlib import Path
import sys
from typing import Optional

PKG = Path(__file__).resolve().parents[1]


def _load(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


training = _load("train_handover_policy", PKG / "tools" / "train_handover_policy.py")


def export(model_path: Path, out: Optional[Path] = None) -> Path:
    """Write the model's policy.npz (default: policy.npz next to it); return its path."""
    from sb3_contrib import MaskablePPO

    model_path = Path(model_path).expanduser()
    if not model_path.is_file():
        raise ValueError(f"{model_path}: no such model")
    model = MaskablePPO.load(model_path, device="cpu")
    run = model_path.with_name("run.json")
    info = json.loads(run.read_text()) if run.exists() else {}
    out = Path(out) if out is not None else model_path.with_name("policy.npz")
    training.save_policy(model, out, info)
    training.policy.load_weights(out)  # what the baseline will do: refuse a bad file now
    return out


def main(argv: Optional[list[str]] = None) -> int:
    """Export one model; 0 on success."""
    parser = argparse.ArgumentParser(description="Export a handover policy to policy.npz.")
    parser.add_argument("model", type=Path, help="model.zip of train_handover_policy.py")
    parser.add_argument("--out", type=Path, default=None, help="default: policy.npz beside it")
    args = parser.parse_args(argv)
    print(f"{args.model} -> {export(args.model, args.out)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
