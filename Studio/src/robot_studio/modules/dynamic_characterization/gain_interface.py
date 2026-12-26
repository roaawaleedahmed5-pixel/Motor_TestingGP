"""Verified controller gain configuration transactions."""

from dataclasses import dataclass
from .gain_parameters import GainParameters


class GainTransactionError(RuntimeError):
    pass


@dataclass(frozen=True)
class GainTransaction:
    node: int
    previous: GainParameters
    applied: GainParameters


class GainInterface:
    def __init__(self, read, write, verify_disabled):
        self.read = read
        self.write = write
        self.verify_disabled = verify_disabled

    def snapshot(self, node):
        return GainParameters(
            self.read(node, 0x60F9, 1),
            self.read(node, 0x60F9, 2),
            self.read(node, 0x60FB, 1),
        )

    def require_disabled(self, node):
        if not self.verify_disabled(node):
            raise GainTransactionError(
                f"J{node}: disabled state not verified"
            )

    def _configure(self, node, gains):
        self.require_disabled(node)

        for (index, subindex), value in gains.registers().items():
            self.require_disabled(node)

            current = self.read(node, index, subindex)

            if current != value:
                self.write(node, index, subindex, value)

            actual = self.read(node, index, subindex)

            if actual != value:
                raise GainTransactionError(
                    f"J{node}: readback mismatch "
                    f"{index:04X}:{subindex:02X}"
                )

        self.require_disabled(node)

        if self.snapshot(node) != gains:
            raise GainTransactionError(
                f"J{node}: final gain verification failed"
            )

    def apply(self, node, candidate):
        self.require_disabled(node)
        previous = self.snapshot(node)

        if (
            candidate.velocity_kp % 2 != previous.velocity_kp % 2
            or candidate.position_kp % 2 != previous.position_kp % 2
        ):
            raise GainTransactionError(
                "Unrelated register functionality changed"
            )

        try:
            self._configure(node, candidate)
        except Exception as error:
            try:
                self._configure(node, previous)
            except Exception as rollback_error:
                raise GainTransactionError(
                    f"J{node}: configuration failed; "
                    "rollback could not be verified"
                ) from rollback_error

            raise GainTransactionError(
                f"J{node}: configuration failed; "
                "original gains restored"
            ) from error

        return GainTransaction(node, previous, candidate)

    def restore(self, transaction):
        self.require_disabled(transaction.node)
        self._configure(
            transaction.node,
            transaction.previous,
        )
