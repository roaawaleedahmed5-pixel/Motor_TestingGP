from robot_studio.modules.dynamic_characterization.candidates import (
    generate_group_candidates,
)
from robot_studio.modules.dynamic_characterization.gain_parameters import (
    GainParameters,
)
from robot_studio.modules.dynamic_characterization.search_envelope import (
    GainSearchEnvelope,
)


def test_automatic_group_candidate_generation():
    baseline = (
        GainParameters(3000, 10, 3000),
        GainParameters(3001, 10, 3001),
    )

    envelope = GainSearchEnvelope(
        GainParameters(2800, 8, 2800),
        GainParameters(3200, 12, 3200),
    )

    envelopes = (envelope, envelope)

    groups = generate_group_candidates(
        baseline, envelopes, samples=128
    )

    assert groups
    assert len(groups) == len(set(groups))
    assert baseline not in groups

    for group in groups:
        assert len(group) == len(baseline)

        for gains, original in zip(group, baseline):
            assert envelope.contains(gains)
            assert gains.velocity_kp % 2 == original.velocity_kp % 2
            assert gains.position_kp % 2 == original.position_kp % 2

    assert groups == generate_group_candidates(
        baseline, envelopes, samples=128
    )
