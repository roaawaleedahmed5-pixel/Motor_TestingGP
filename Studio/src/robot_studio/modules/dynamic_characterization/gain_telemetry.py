"""Decode verified firmware gain telemetry."""

from .gain_parameters import GainParameters


def parse_gain_telemetry(line):
    kind, _, payload = line.strip().partition(",")

    if kind not in (
        "INIT_GAIN_BASELINE",
        "INIT_GAIN_VERIFIED",
    ):
        return None

    fields = dict(
        item.split("=", 1)
        for item in payload.split(",")
    )

    return (
        kind,
        int(fields["node"]),
        GainParameters(
            int(fields["kpv"]),
            int(fields["ti"]),
            int(fields["kpp"]),
        ),
    )
