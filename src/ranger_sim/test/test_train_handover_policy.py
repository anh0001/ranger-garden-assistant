"""
Unit tests for tools/train_handover_policy.py and tools/export_handover_policy.py (Stage 1).

Needs the training environment (~/.venvs/handover-train: sb3_contrib, torch,
gymnasium); skipped in the ROS Python by a skip marker (the launch_testing
plugin imports every test module: a Skipped at import would skip them all).
Trains for 2048 and 1024 steps on 2 environments: several minutes.
"""

import csv
import importlib.util
import json
from pathlib import Path

import numpy
import pytest

try:
    import sb3_contrib
except ImportError:
    sb3_contrib = None

pytestmark = pytest.mark.skipif(sb3_contrib is None,
                                reason="needs sb3_contrib (the training environment)")
PKG = Path(__file__).resolve().parents[1]
STEPS, ENVS = 2048, 2


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _modules():
    training = _load("train_handover_policy", PKG / "tools" / "train_handover_policy.py")
    exporter = _load("export_handover_policy", PKG / "tools" / "export_handover_policy.py")
    return training, exporter


def _train(out, timesteps):
    training, _ = _modules()
    assert training.main(["--seed", "0", "--out", str(out), "--timesteps", str(timesteps),
                          "--envs", str(ENVS), "--eval-every", "1000000"]) == 0
    return out


def _losses(out):
    with (out / "progress.csv").open(newline="") as handle:
        return [row["train/loss"] for row in csv.DictReader(handle)]


@pytest.fixture(scope="module")
def trained(tmp_path_factory):
    return _train(tmp_path_factory.mktemp("seed0"), STEPS)


def test_the_environment_uses_the_system_numpy():
    assert numpy.__file__.startswith("/usr/lib/python3/dist-packages/")


def test_a_short_run_writes_its_record_and_its_model(trained):
    info = json.loads((trained / "run.json").read_text())

    assert info["seed"] == 0 and info["timesteps"] == STEPS and info["envs"] == ENVS
    assert info["versions"]["sb3_contrib"] == sb3_contrib.__version__
    assert len(info["commit"]) == 40 and isinstance(info["dirty"], bool)
    assert set(info["config_sha256"]) == {"config/handover.yaml", "config/handover_sim.yaml"}
    assert (trained / "model.zip").is_file() and (trained / "policy.npz").is_file()
    assert len(_losses(trained)) >= 3
    # Stage 1b: the observation version is recorded and travels with the weights.
    assert info["observation_version"] == 2
    weights = _modules()[0].policy.load_weights(trained / "policy.npz")
    assert int(weights["observation_version"]) == 2


def test_the_same_seed_gives_the_same_first_update(trained, tmp_path):
    again = _train(tmp_path / "again", 1024)

    # The csv logger dumps an iteration before its update: the first loss is in row 2.
    assert _losses(again)[1] != "" and _losses(again)[1] == _losses(trained)[1]


def test_the_exported_policy_picks_the_models_actions(trained, tmp_path):
    training, exporter = _modules()
    policy = training.policy
    model = sb3_contrib.MaskablePPO.load(trained / "model.zip", device="cpu")
    weights = policy.load_weights(exporter.export(trained / "model.zip", tmp_path / "p.npz"))
    rng = numpy.random.default_rng(0)
    observations = rng.uniform(-2.0, 2.0, (1000, policy.OBS_DIM)).astype(numpy.float32)
    masks = rng.random((1000, policy.ACTION_DIM)) < 0.3
    masks[numpy.arange(1000), rng.integers(0, policy.ACTION_DIM, 1000)] = True

    for obs, mask in zip(observations, masks):
        action, _ = model.predict(obs, action_masks=mask, deterministic=True)
        assert policy.forward(weights, obs, mask) == int(action)


def test_the_exported_policy_plays_set_b_as_the_model(trained):
    training, _ = _modules()
    envs, policy = training.envs, training.policy
    cfg = envs.core.default_config()
    model = sb3_contrib.MaskablePPO.load(trained / "model.zip", device="cpu")
    weights = policy.load_weights(trained / "policy.npz")
    env = envs.HandoverEnv()

    for spec in envs.test_set_b()[:20]:
        expected = envs.sim.run_episode(spec, lambda c: policy.PolicyDecisions(c, weights), cfg)
        try:
            obs, _ = env.reset(options={"spec": spec})
        except ValueError:  # no decision of the policy at all
            assert expected["outcome"] == "no_standoff"
            continue
        terminated = False
        while not terminated:
            action, _ = model.predict(obs, action_masks=env.action_masks(), deterministic=True)
            obs, _, terminated, truncated, info = env.step(int(action))
            assert not truncated
        assert info["row"] == expected, spec.info.episode_id


def test_the_validation_line_has_the_delivery_primary():
    training, _ = _modules()
    rows = [{"outcome": "handover", "hand_extends": "1", "success": "1",
             "time_outside_70_sec": "5.0", "delivery_outside_70_sec": "12.0",
             "duration_sec": "90.0", "waiting_sec": "1.0", "person_reach_m": "0.3"},
            {"outcome": "timeout", "hand_extends": "0", "success": "0",
             "time_outside_70_sec": "0.0", "delivery_outside_70_sec": "40.0",
             "duration_sec": "190.0", "waiting_sec": "12.0", "person_reach_m": ""}]

    line = training.validation_summary(rows, 50000)

    assert tuple(line) == training.VALIDATION_COLUMNS
    assert training.VALIDATION_COLUMNS[-1] == "delivery_primary_mean_sec"
    assert line["delivery_primary_mean_sec"] == 12.0 and line["primary_mean_sec"] == 5.0


def test_re_exporting_a_model_without_an_observation_version_keeps_version_1(trained, tmp_path):
    training, _ = _modules()
    model = sb3_contrib.MaskablePPO.load(trained / "model.zip", device="cpu")

    training.save_policy(model, tmp_path / "old.npz", {"seed": 0})  # a Stage 1 run.json

    assert int(training.policy.load_weights(tmp_path / "old.npz")["observation_version"]) == 1


# ---- Stage 3: training with the offer lock ----------------------------------------------------


def _args(training, tmp_path, *extra):
    return training._parser().parse_args(["--seed", "0", "--out", str(tmp_path), *extra])


def test_a_run_is_unlocked_by_default_and_records_it(trained, tmp_path):
    training, _ = _modules()

    assert json.loads((trained / "run.json").read_text())["offer_lock"] == "off"
    meta = json.loads(str(training.policy.load_weights(trained / "policy.npz")["meta"]))
    assert meta["offer_lock"] == "off"
    assert _args(training, tmp_path).offer_lock == "off"


def test_the_lock_reaches_the_record_the_environments_and_the_validation(tmp_path, monkeypatch):
    training, _ = _modules()
    args = _args(training, tmp_path, "--offer-lock", "hand_and_place")
    seen = {}

    def run_specs(specs, decider, jobs=1, timing=None, offer_lock="off"):
        seen["offer_lock"] = offer_lock
        return [{"outcome": "handover", "hand_extends": "1", "success": "1",
                 "time_outside_70_sec": "5.0", "delivery_outside_70_sec": "12.0",
                 "duration_sec": "90.0", "waiting_sec": "1.0", "person_reach_m": "0.3"}]

    monkeypatch.setattr(training.simbatch, "run_specs", run_specs)

    info = training.run_info(["--seed", "0"], args)
    env = training.make_env(0, 0, args.offer_lock)()
    env.reset()
    training.validate(tmp_path / "policy.npz", 1000, 1, [object()], args.offer_lock)

    assert info["offer_lock"] == "hand_and_place"
    assert env._observer.offer_lock == "hand_and_place"
    assert seen == {"offer_lock": "hand_and_place"}


def test_an_unknown_lock_is_refused_by_the_parser(tmp_path):
    training, _ = _modules()

    with pytest.raises(SystemExit):
        _args(training, tmp_path, "--offer-lock", "always")
