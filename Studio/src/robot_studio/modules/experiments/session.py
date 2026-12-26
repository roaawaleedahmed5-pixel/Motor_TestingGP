"""Desktop acquisition lifecycle for one test, recorded or shown live only."""
from collections import deque
from time import monotonic, monotonic_ns, time_ns

from .profiles import regression_profile
from .storage import LiveOnly, Recorder
from .telemetry import STATES, auxiliary_sample, diagnostic, firmware_sample, shutdown_sample, signed, status_sample


class ExperimentSession:
    def __init__(self, root):
        self.root = root
        self.recorder = None
        self.token = None
        self.samples = deque(maxlen=3600)
        self.events = deque(maxlen=800)
        self.terminal = None
        self.terminal_due = 0.0
        self.start_requested = False
        self.last_state = None
        self.changed = 0

    @property
    def capturing(self):
        return self.token is not None

    def begin(self, configuration, boundary, save=True):
        if self.capturing:
            self.finish("interrupted", "Capture superseded by new preparation")
        mode = configuration["mode"]
        label, points = regression_profile(mode)
        x_label = "time_ms" if mode == 7 else "step"
        profile = [(x_label, label), *((p.time_ms, p.value) for p in points)]
        if configuration.get("profile"):
            profile = [("step", "motor speed request (rpm)", "output speed request (rpm)", "hold_ms"),
                       *((index, step["speed_rpm"], step.get("output_rpm"), step["hold_ms"])
                         for index, step in enumerate(configuration["profile"], 1))]
        self.recorder = Recorder(self.root, configuration, profile) if save else LiveOnly(configuration)
        self.token = int(self.recorder.run_id[:8], 16) or 1
        self._boundary = f"> {boundary},"
        self.samples.clear()
        self.events.clear()
        self.terminal = None
        self.start_requested = False
        self.last_state = None
        self.changed += 1
        return self.token

    def event(self, name, **fields):
        if self.capturing:
            self._event({"type": name, "host_monotonic_ns": monotonic_ns(), "host_wall_ns": time_ns(),
                         "fields": fields})

    def _event(self, event):
        self.events.append(event)
        self.recorder.offer("event", event)
        self.changed += 1

    def _sample(self, sample):
        if sample is not None:
            self.samples.append(sample)
            self.recorder.offer("sample", sample)
            self.changed += 1

    def observe(self, kind, value, mono, wall):
        if not self.capturing:
            return
        if self._boundary:
            if kind != "raw" or not value.startswith(self._boundary):
                return
            self._boundary = None
        run_id = self.recorder.run_id
        node, mode = (self.recorder.configuration[key] for key in ("node", "mode"))
        if kind == "status":
            if value.mode != mode:
                return
            self._sample(status_sample(run_id, node, mode, value, mono, wall))
            state = value.state, value.reason
            if state != self.last_state:
                self._event({"type": "MODE_STATE", "host_monotonic_ns": mono, "host_wall_ns": wall,
                             "fields": {"state": STATES[value.state], "reason": value.reason,
                                        "step": value.step, "total": value.total}})
                self.last_state = state
            if value.state in (5, 6, 7) and self.terminal is None:
                self.terminal = {"state": STATES[value.state], "reason": value.reason,
                                 "step": value.step, "total": value.total, "authoritative": True,
                                 "firmware_statusword": value.statusword,
                                 "terminal_host_wall_ns": wall}
                if value.state == 6:
                    self.terminal.update(fault_position=signed(value.position, 32),
                                         fault_velocity=signed(value.velocity, 16))
                # Keep the recorder alive for the bounded optional footer;
                # the firmware's terminal state is already authoritative.
                self.terminal_due = monotonic() + (2.2 if mode == 7 else
                    1.0 if self.recorder.configuration.get("native_observation_target_hz") == 20 else 0.3)
            return
        self.recorder.offer("raw", {"host_monotonic_ns": mono, "host_wall_ns": wall, "line": value})
        event = diagnostic(value, mono, wall)
        if event and event["type"] == "STUDIO_TEL_END":
            if event["fields"].get("token") != str(self.token):
                self.event("TELEMETRY_REJECTED", reason="Footer token mismatch")
                event = None
        if event:
            self._event(event)
            self._sample(shutdown_sample(run_id, node, mode, event))
        if value.startswith(("STUDIO_TEL,", "STUDIO_AUX,")):
            decode = firmware_sample if value.startswith("STUDIO_TEL,") else auxiliary_sample
            try:
                self._sample(decode(run_id, node, mode, self.token, value, mono, wall))
            except ValueError as exc:
                self.event("TELEMETRY_REJECTED", reason=str(exc))

    def finish(self, state, reason):
        if self.capturing:
            self.recorder.finish(self.terminal or {"state": state, "reason": reason, "authoritative": False})
            self.token = None
            self.changed += 1

    def poll(self):
        if self.capturing and self.terminal and monotonic() >= self.terminal_due:
            self.finish("interrupted", "Capture closed")
            return True
        return False
