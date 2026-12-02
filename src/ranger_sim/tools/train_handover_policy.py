#!/usr/bin/env python3
r"""
Train the handover policy with MaskablePPO in the kinematic simulator (Stage 1).

See docs/sim_handover_policy.md. Runs in the training environment only
(tools/setup_handover_venv.sh), never in the ROS Python, without sourcing ROS:

  PYTHONNOUSERSITE=1 ~/.venvs/handover-train/bin/python \
      src/ranger_sim/tools/train_handover_policy.py --seed 0 \
      --out ~/.ros/handover_results/stage1/train/seed0

One fixed configuration, no search (HYPERPARAMETERS): MlpPolicy [64, 64] tanh,
n_steps 256 per environment, batch 256, 10 epochs, learning rate 3e-4, gamma
0.999, GAE lambda 0.95, clip 0.2, entropy 0.01, no observation normalisation;
--envs environments (default 8) in a SubprocVecEnv (fork), each sampling the
training distribution from numpy.random.default_rng([seed, index]);
torch.set_num_threads(1). --resume <model.zip> continues a run to --timesteps
(the plan's one extension: Stage 1b continues every seed to 600000 when
delivery_primary_mean_sec fell by more than 2 s between 250000 and 300000
steps in any seed).

Writes into --out: run.json at start (the command, the seed, the library and
Python versions, the git commit and whether the tree was dirty, the SHA-256
of config/handover.yaml and config/handover_sim.yaml, the hyperparameters),
progress.csv (SB3's csv logger), every --eval-every steps a checkpoint
model_<steps>.zip, its NumPy policy_<steps>.npz and a line of validation.csv
(the 200 validation episodes played by handover_policy.PolicyDecisions in
--envs forked processes: the model's deterministic actions), then model.zip
and policy.npz. Results are reported in the locked metrics, never in reward.
Simulation only.
"""

import argparse
import csv
from datetime import datetime, timezone
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import platform
import statistics
import subprocess
import sys
import time
from typing import Optional

PKG = Path(__file__).resolve().parents[1]
REPO = PKG.parents[1]
HYPERPARAMETERS = {
    "n_steps": 256, "batch_size": 256, "n_epochs": 10, "learning_rate": 3e-4, "gamma": 0.999,
    "gae_lambda": 0.95, "clip_range": 0.2, "ent_coef": 0.01,
}
NET_ARCH = [64, 64]
DEFAULT_TIMESTEPS = 300000
DEFAULT_ENVS = 8
EVAL_EVERY = 50000
CONFIGS = ("config/handover.yaml", "config/handover_sim.yaml")
VALIDATION_COLUMNS = ("timesteps", "episodes", "delivered", "success_rate", "primary_mean_sec",
                      "outside_70_mean_sec", "duration_mean_sec", "return_mean", "stopped",
                      "delivery_primary_mean_sec")  # Stage 1b: the extension rule reads it
LIBRARIES = ("torch", "stable_baselines3", "sb3_contrib", "gymnasium", "numpy", "cloudpickle")


def _load(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


envs = _load("handover_env", PKG / "scripts" / "handover_env.py")
simbatch = _load("run_handover_sim_batch", PKG / "tools" / "run_handover_sim_batch.py")
policy = envs.policy


# ---- the record of a run -----------------------------------------------------------------


def _git(*args: str) -> str:
    result = subprocess.run(["git", *args], cwd=REPO, capture_output=True, text=True,
                            check=False)
    return result.stdout.strip()


def library_versions() -> dict:
    """Return the versions of Python and the training libraries."""
    versions = {"python": platform.python_version()}
    for name in LIBRARIES:
        try:
            versions[name] = __import__(name).__version__
        except ImportError:
            versions[name] = None
    return versions


def run_info(argv: list[str], args: argparse.Namespace) -> dict:
    """Return run.json: what reproduces the run."""
    return {
        "command": [sys.executable, *argv], "seed": args.seed, "timesteps": args.timesteps,
        "envs": args.envs, "eval_every": args.eval_every, "resume": str(args.resume or ""),
        "hyperparameters": HYPERPARAMETERS, "net_arch": NET_ARCH, "activation": "tanh",
        "observation_version": policy.OBSERVATION_VERSION,
        "offer_lock": args.offer_lock,
        "versions": library_versions(), "commit": _git("rev-parse", "HEAD"),
        "dirty": bool(_git("status", "--porcelain", "--", "src/ranger_sim")),
        "config_sha256": {name: hashlib.sha256((PKG / name).read_bytes()).hexdigest()
                          for name in CONFIGS},
        "started": datetime.now(timezone.utc).isoformat(timespec="seconds"),
    }


# ---- the network's arrays --------------------------------------------------------------------


def policy_arrays(model) -> dict:
    """Return the policy network of a MaskablePPO model as handover_policy's arrays."""
    import torch

    linears = [m for m in model.policy.mlp_extractor.policy_net if isinstance(m, torch.nn.Linear)]
    arrays = {}
    for i, layer in enumerate(linears):
        arrays[f"hidden_w_{i}"] = layer.weight.detach().cpu().numpy().copy()
        arrays[f"hidden_b_{i}"] = layer.bias.detach().cpu().numpy().copy()
    arrays["action_w"] = model.policy.action_net.weight.detach().cpu().numpy().copy()
    arrays["action_b"] = model.policy.action_net.bias.detach().cpu().numpy().copy()
    return arrays


def save_policy(model, path: Path, info: dict) -> None:
    """
    Write the model's policy.npz with the run's record.

    The observation version is the run's (run.json); a run without one is
    Stage 1's (version 1), so re-exporting a Stage 1 model keeps its features.
    """
    meta = {key: info.get(key) for key in ("seed", "commit", "dirty", "versions",
                                           "config_sha256")}
    meta["offer_lock"] = info.get("offer_lock", policy.OFFER_LOCK_OFF)
    meta["timesteps"] = int(model.num_timesteps)
    policy.save_weights(path, policy_arrays(model), meta,
                        observation_version=int(info.get("observation_version", 1)))


# ---- validation ------------------------------------------------------------------------------


def _number(row: dict, key: str) -> Optional[float]:
    value = row.get(key)
    return None if value in (None, "") else float(value)


def _mean(values: list) -> Optional[float]:
    values = [v for v in values if v is not None]
    return round(statistics.fmean(values), 4) if values else None


def validation_summary(rows: list[dict], timesteps: int) -> dict:
    """Return validation.csv's line of the rows (the locked metrics, not the reward)."""
    delivered = [r for r in rows if r["outcome"] in envs.metrics_model.SUCCESSES]
    hand = [r for r in delivered if int(r["hand_extends"])]
    return {
        "timesteps": timesteps, "episodes": len(rows), "delivered": len(delivered),
        "success_rate": round(sum(int(r["success"]) for r in rows) / len(rows), 4),
        "primary_mean_sec": _mean([_number(r, "time_outside_70_sec") for r in hand]),
        "outside_70_mean_sec": _mean([_number(r, "time_outside_70_sec") for r in delivered]),
        "duration_mean_sec": _mean([_number(r, "duration_sec") for r in delivered]),
        "return_mean": _mean([envs.episode_return(r) for r in rows]),
        "stopped": sum(r["outcome"] == "stopped" for r in rows),
        "delivery_primary_mean_sec": _mean([_number(r, envs.VIEW_COST_COLUMN) for r in hand]),
    }


def validate(weights_path: Path, timesteps: int, jobs: int, specs: list,
             offer_lock: str = policy.OFFER_LOCK_OFF) -> dict:
    """Play the validation episodes with the policy file (under its lock); return their summary."""
    rows = simbatch.run_specs(specs, f"{simbatch.POLICY_PREFIX}{weights_path}", jobs,
                              offer_lock=offer_lock)
    return validation_summary(rows, timesteps)


def _append(path: Path, row: dict) -> None:
    new = not path.exists()
    with path.open("a", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=VALIDATION_COLUMNS)
        if new:
            writer.writeheader()
        writer.writerow(row)


# ---- training ----------------------------------------------------------------------------------


def make_env(seed: int, index: int, offer_lock: str = policy.OFFER_LOCK_OFF):
    """Return a factory of the index-th training environment (with the run's offer lock)."""
    def make():
        return envs.HandoverEnv(train_seed=seed, env_index=index, offer_lock=offer_lock)
    return make


def _callback(out: Path, info: dict, every: int, jobs: int, specs: list):
    from stable_baselines3.common.callbacks import BaseCallback

    class Validation(BaseCallback):
        """Every `every` steps: a checkpoint, its policy file, a line of validation.csv."""

        def __init__(self) -> None:
            super().__init__()
            self.next_at = None

        def _on_training_start(self) -> None:
            self.next_at = (self.model.num_timesteps // every + 1) * every

        def _on_step(self) -> bool:
            if self.model.num_timesteps >= self.next_at:
                self.checkpoint()
                self.next_at += every
            return True

        def checkpoint(self) -> None:
            steps = int(self.model.num_timesteps)
            self.model.save(out / f"model_{steps}.zip")
            weights = out / f"policy_{steps}.npz"
            save_policy(self.model, weights, info)
            summary = validate(weights, steps, jobs, specs,
                               info.get("offer_lock", policy.OFFER_LOCK_OFF))
            _append(out / "validation.csv", summary)
            print(f"[{steps}] validation: {json.dumps(summary)}", flush=True)

    return Validation()


def train(args: argparse.Namespace, info: dict) -> None:
    """Train (or continue) one seed; write the model, its policy file and the validation."""
    import torch
    from sb3_contrib import MaskablePPO
    from stable_baselines3.common.logger import configure
    from stable_baselines3.common.vec_env import SubprocVecEnv

    torch.set_num_threads(1)
    out = args.out
    vec = SubprocVecEnv([make_env(args.seed, i, args.offer_lock) for i in range(args.envs)],
                        start_method="fork")
    try:
        if args.resume:
            model = MaskablePPO.load(args.resume, env=vec, device="cpu")
        else:
            model = MaskablePPO(
                "MlpPolicy", vec, seed=args.seed, device="cpu", verbose=0,
                policy_kwargs={"net_arch": NET_ARCH, "activation_fn": torch.nn.Tanh},
                **HYPERPARAMETERS)
        model.set_logger(configure(str(out), ["csv"]))
        specs = envs.validation_set()[:args.validation]
        callback = _callback(out, info, args.eval_every, args.envs, specs)
        started = time.time()
        model.learn(total_timesteps=args.timesteps, callback=callback,
                    reset_num_timesteps=not args.resume)
        elapsed = time.time() - started
        model.save(out / "model.zip")
        save_policy(model, out / "policy.npz", info)
        print(f"{model.num_timesteps} steps in {elapsed:.0f} s "
              f"({model.num_timesteps / max(elapsed, 1e-9):.1f} steps/s) -> {out}", flush=True)
    finally:
        vec.close()


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Train the handover policy (MaskablePPO).")
    parser.add_argument("--seed", type=int, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--timesteps", type=int, default=DEFAULT_TIMESTEPS)
    parser.add_argument("--envs", type=int, default=DEFAULT_ENVS)
    parser.add_argument("--eval-every", type=int, default=EVAL_EVERY)
    parser.add_argument("--validation", type=int, default=envs.SEEDS["validation_episodes"],
                        help="validation episodes per checkpoint (default all 200)")
    parser.add_argument("--resume", type=Path, default=None, help="continue this model.zip")
    parser.add_argument("--offer-lock", choices=policy.OFFER_LOCKS,
                        default=policy.OFFER_LOCK_OFF,
                        help="Stage 3: train (and validate) under this waiting mask "
                             "(handover_policy.wait_mask; default off)")
    return parser


def main(argv: Optional[list[str]] = None) -> int:
    """Write run.json, train, write the model; 0 on success."""
    argv = sys.argv[1:] if argv is None else argv
    args = _parser().parse_args(argv)
    if args.envs < 1 or args.timesteps < 1 or args.eval_every < 1 or args.validation < 1:
        raise SystemExit("--envs, --timesteps, --eval-every and --validation must be positive")
    if os.environ.get("PYTHONNOUSERSITE") != "1":
        print("warning: PYTHONNOUSERSITE is not 1 (~/.local can shadow the pinned libraries)",
              file=sys.stderr)
    args.out = args.out.expanduser()
    args.out.mkdir(parents=True, exist_ok=True)
    info = run_info([str(Path(__file__).resolve()), *argv], args)
    name = "run.json" if not args.resume else f"run_resume_{args.timesteps}.json"
    (args.out / name).write_text(json.dumps(info, indent=2) + "\n")
    train(args, info)
    return 0


if __name__ == "__main__":
    sys.exit(main())
