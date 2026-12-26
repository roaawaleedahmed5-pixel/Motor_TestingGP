from types import SimpleNamespace

from robot_studio.modules.dynamic_characterization.adaptive_search import AdaptiveGainSearch
from robot_studio.modules.dynamic_characterization.gain_parameters import GainParameters
from robot_studio.modules.dynamic_characterization.online_tuning import OnlineTuningExecutor
from robot_studio.modules.sync_testing.service import SyncProfile


def test_local_gain_search():
    original = (GainParameters(3000, 10, 3000), GainParameters(3001, 10, 3001))
    search = AdaptiveGainSearch()
    candidates = search.candidates(original, original)
    assert candidates and len(set(candidates)) == len(candidates)
    assert original not in candidates
    for group in candidates:
        changes = 0
        for g, b in zip(group, original):
            assert g.velocity_kp % 2 == b.velocity_kp % 2
            assert g.position_kp % 2 == b.position_kp % 2
            changes += sum(a != z for a, z in zip(g.as_tuple(), b.as_tuple()))
        assert changes == 1
    initial = search.fraction
    search.observe(True)
    assert search.fraction > initial
    search.observe(False)
    assert search.fraction < initial


def test_blank_bounds_full_loop(tmp_path):
    profile = SyncProfile((2, 3), (1000, -2000), 4000)
    engine = OnlineTuningExecutor(profile, tmp_path, (), 2)
    baseline = (GainParameters(3000, 10, 3000), GainParameters(3001, 10, 3001))
    def prepare():
        p = engine.begin()
        engine.readback = dict(zip(engine.nodes, baseline))
        if p.gains:
            engine.verified = dict(zip(engine.nodes, p.gains))
        return engine.ready_action()

    def finish_motion(error):
        engine.mark_running()
        for node in engine.nodes:
            engine.metrics[node] = {"rms_deg": error, "peak_deg": error}
            engine.terminal[node] = SimpleNamespace(
                state=5, disable_verified=True, reason="COMPLETE", cycles=2800,
                feedback_valid=True, reference=1000, actual=1000)
        assert engine.outcome() == "complete"
        assert engine.finish("complete")

    assert prepare() == "start"
    finish_motion(1.0)
    assert engine.kind == "candidate"
    first = engine.current.profile.gains
    assert first != baseline
    assert prepare() == "start"
    finish_motion(0.5)
    assert engine.kind == "candidate"
    assert engine.current.profile.gains not in (baseline, first)
    assert prepare() == "start"
    finish_motion(0.8)
    assert engine.kind == "validation"
    assert engine.current.profile.gains == first
    assert prepare() == "start"
    finish_motion(0.5)
    assert engine.kind == "commit"
    assert engine.current.profile.gains == first
    assert prepare() == "stop"
    for node in engine.nodes:
        engine.terminal[node] = SimpleNamespace(
            state=7, disable_verified=True, reason="STOPPED", cycles=0,
            feedback_valid=True, reference=1000, actual=1000)
    assert engine.outcome() == "configured"
    assert not engine.finish("configured")
    assert engine.phase == "complete"
    assert engine.selection == first
