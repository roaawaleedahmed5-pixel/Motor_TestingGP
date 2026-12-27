"""Observed nominal CAN utilization from cumulative firmware counters."""

class BusLoadMonitor:
    def __init__(self, bitrate=1_000_000):
        if bitrate <= 0:
            raise ValueError("Invalid CAN bitrate")
        self.bitrate = bitrate
        self.reset()

    def reset(self):
        self.previous = None
        self.total_bits = 0
        self.total_us = 0
        self.peak = 0.0

    def update(self, line):
        if line.startswith("STUDIO_BOOT,"):
            self.reset()
            return None

        if not line.startswith("CAN_LOAD,"):
            return None

        try:
            timestamp, tx, rx = map(int, line.split(",")[1:])
        except ValueError:
            return None

        if timestamp < 0 or not all(0 <= x < 2**32 for x in (tx, rx)):
            return None

        previous = self.previous
        self.previous = timestamp, tx, rx

        if previous is None:
            return None

        dt = timestamp - previous[0]

        if dt <= 0:
            self.reset()
            self.previous = timestamp, tx, rx
            return None

        tx_bits = (tx - previous[1]) & 0xffffffff
        rx_bits = (rx - previous[2]) & 0xffffffff
        bits = tx_bits + rx_bits
        capacity = self.bitrate * dt / 1_000_000

        if bits > capacity * 1.05:
            self.reset()
            self.previous = timestamp, tx, rx
            return None

        load = 100 * bits / capacity
        self.total_bits += bits
        self.total_us += dt
        self.peak = max(self.peak, load)

        return {
            "load": load,
            "tx": 100 * tx_bits / capacity,
            "rx": 100 * rx_bits / capacity,
            "peak": self.peak,
            "average": 100 * self.total_bits * 1_000_000 /
                       (self.bitrate * self.total_us),
        }
