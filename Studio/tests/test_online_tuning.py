from dataclasses import replace
from robot_studio.modules.dynamic_characterization.online_tuning import (
    OnlineTuningExecutor, load_candidates,
)
from robot_studio.modules.dynamic_characterization.gain_parameters import GainParameters
from robot_studio.modules.sync_testing.service import SyncProfile, SyncStatus
import json

BASE = (GainParameters(100, 50, 200), GainParameters(200, 60, 300))
CAND = (GainParameters(110, 50, 220), GainParameters(210, 60, 320))


def _engine(folder):
    profile = SyncProfile((2, 3), (1000, -1000), 4000)
    return OnlineTuningExecutor(profile, folder, (CAND,), 1)


def _ready(e, original, requested=None):
    p = e.begin()
    for i, n in enumerate(p.nodes):
        for kind, values in (("BASELINE", original), ("VERIFIED", requested)):
            if values:
                a, b, c = values[i].as_tuple()
                e.observe_log(f"INIT_GAIN_{kind},node={n},kpv={a},ti={b},kpp={c}")
    return e.ready_action()


def _terminal(e, error, state=5):
    for node in e.nodes:
        if state == 5:
            e.observe_log(f"SYNC_TRACK_STATS,node={node},samples=100,peak_counts={error},sum_counts={100*error},mean_squared_counts={error**2}")
        e.observe_status(SyncStatus(state, 2, 2, 100, 100, node, 0, error, 0,
                                    True, True, "COMPLETE" if state == 5 else "STOPPED", 0))


def test_full_online_tuning(tmp_path):
    e = _engine(tmp_path)
    assert _ready(e, BASE) == "start"
    _terminal(e, 100)
    assert e.finish(e.outcome())
    assert _ready(e, BASE, CAND) == "start"
    _terminal(e, 20)
    assert e.finish(e.outcome())
    assert e.kind == "validation"
    assert _ready(e, CAND, CAND) == "start"
    _terminal(e, 25)
    assert e.finish(e.outcome())
    assert e.kind == "commit"
    assert _ready(e, CAND, CAND) == "stop"
    _terminal(e, 0, 7)
    assert e.outcome() == "configured"
    assert not e.finish(e.outcome())
    report = json.loads((tmp_path / "autotuning.json").read_text())
    assert report["committed"]
    assert report["selected"]["2"] == list(CAND[0].as_tuple())
    assert len(report["trials"]) == 3


def test_bad_validation_restores_original(tmp_path):
    e = _engine(tmp_path)
    assert _ready(e, BASE) == "start"
    _terminal(e, 100)
    assert e.finish(e.outcome())
    assert _ready(e, BASE, CAND) == "start"
    _terminal(e, 20)
    assert e.finish(e.outcome())
    assert _ready(e, CAND, CAND) == "start"
    _terminal(e, 110)
    assert e.finish(e.outcome())
    assert e.current.profile.gains == BASE
    assert _ready(e, CAND, BASE) == "stop"


def test_missing_readback_prevents_start(tmp_path):
    e = _engine(tmp_path)
    e.begin()
    assert e.ready_action() == "abort"
    _terminal(e, 0, 7)
    assert e.outcome() == "failed"
    assert not e.finish(e.outcome())


def test_fault_does_not_propose_another_trial(tmp_path):
    e = _engine(tmp_path)
    assert _ready(e, BASE) == "start"
    _terminal(e, 0, 6)
    assert e.outcome() == "failed"
    assert not e.finish("failed")
    assert not e.active


def test_candidate_file_node_mapping(tmp_path):
    path = tmp_path / "gains.json"
    path.write_text(json.dumps({"candidates": [{"2": list(CAND[0].as_tuple()),
                                               "3": list(CAND[1].as_tuple())}]}))
    assert load_candidates(path, (3, 2)) == ((CAND[1], CAND[0]),)


def test_optimizer_uses_unique_group_tuples(tmp_path):
    pool = tuple(
        (GainParameters(100 + 2*i, 50, 200 + 2*i),
         GainParameters(200, 60 + i, 300))
        for i in range(1, 6)
    )
    e = OnlineTuningExecutor(SyncProfile((2, 3), (1000, -1000), 4000),
                             tmp_path, pool, 4)
    assert _ready(e, BASE) == "start"
    _terminal(e, 100)
    assert e.finish(e.outcome())
    previous = BASE
    tested = set()
    for i in range(4):
        group = e.current.profile.gains
        assert group in pool and group not in tested
        tested.add(group)
        assert _ready(e, previous, group) == "start"
        _terminal(e, 50 + i)
        assert e.finish(e.outcome())
        previous = group
    assert e.optimizer.model is not None
    assert e.kind == "validation"
    assert e.current.profile.gains in tested


def test_checkpoint_resume_interrupted_candidate(tmp_path):
    e = _engine(tmp_path)

    assert _ready(e, BASE) == "start"
    _terminal(e, 100)
    assert e.finish(e.outcome())

    expected = e.current.profile
    observations = e.optimizer.checkpoint()

    assert _ready(e, BASE, CAND) == "start"
    _terminal(e, 0, 6)
    assert not e.finish("failed")

    path = tmp_path / "autotuning.json"
    saved = path.read_bytes()

    restored = OnlineTuningExecutor.from_checkpoint(path)

    assert path.read_bytes() == saved
    assert restored.phase == "idle"
    assert restored.current.profile == expected
    assert restored.optimizer.checkpoint() == observations
    assert restored.original == BASE
    assert restored.iterations == e.iterations
    assert len(restored.trials) == 1
    assert len(restored.interruptions) == 1

    assert _ready(restored, CAND, CAND) == "start"
    _terminal(restored, 20)
    assert restored.finish(restored.outcome())

    assert restored.kind == "validation"
    assert len(restored.optimizer.observations) == 2
    assert len(restored.trials) == 2

    assert (tmp_path / "experiment_002_trajectory.csv").exists()
    assert (tmp_path / "experiment_002_attempt_002_trajectory.csv").exists()


def test_checkpoint_abrupt_interruption(tmp_path):
    e = _engine(tmp_path)

    assert _ready(e, BASE) == "start"
    _terminal(e, 100)
    assert e.finish(e.outcome())

    expected = e.current.profile
    assert _ready(e, BASE, CAND) == "start"

    restored = OnlineTuningExecutor.from_checkpoint(
        tmp_path / "autotuning.json"
    )

    assert restored.current.profile == expected
    assert restored.phase == "idle"
    assert len(restored.optimizer.observations) == 1
    assert restored.interruptions[-1]["outcome"] == "interrupted_session"


def test_optimizer_checkpoint_preserves_proposal_sequence():
    import numpy as np
    from robot_studio.modules.dynamic_characterization.optimizer import BayesianOptimizer

    optimizer = BayesianOptimizer(dimensions=3)
    pool = np.random.default_rng(42).random((100, 3))

    point = optimizer.propose(pool)
    optimizer.observe(point, 1.0)

    restored = BayesianOptimizer.from_checkpoint(
        optimizer.checkpoint()
    )

    np.testing.assert_array_equal(
        optimizer.propose(pool),
        restored.propose(pool),
    )


def test_completed_checkpoint_rejected(tmp_path):
    import pytest

    e = _engine(tmp_path)
    assert _ready(e, BASE) == "start"
    _terminal(e, 100)
    assert e.finish(e.outcome())

    path = tmp_path / "autotuning.json"
    state = json.loads(path.read_text())
    state["committed"] = True
    path.write_text(json.dumps(state))

    with pytest.raises(ValueError, match="already completed"):
        OnlineTuningExecutor.from_checkpoint(path)
