"""Offline checks. No serial hardware or GUI required."""
import csv
import json
import tempfile
import unittest
from pathlib import Path

from robot_studio.acquisition import (
    Frame, export, frame_row, hybrid_slots, plan_capture, pdo_maps,
)


def objects():
    def value(v, width):
        return {"value_unsigned": v, "returned_size": width}
    records = {
        (0x1802, 1): value(0x385, 4),
        (0x1802, 5): value(100, 2),
        (0x1A02, 0): value(2, 1),
        (0x1A02, 1): value(0x60640020, 4),
        (0x1A02, 2): value(0x606C0020, 4),
    }
    for i in (0x6078, 0x6079, 0x2613):
        records[i, 0] = value(0, 2)
    return records


def sdo(seq, timestamp, index, raw, cs=0x4b, node=5):
    return Frame(seq, timestamp, 0x580 + node,
                 bytes([cs]) + index.to_bytes(2, "little") + b"\0"
                 + raw.to_bytes(4, "little"))


class HybridAcquisitionTests(unittest.TestCase):
    def test_plan(self):
        for rate in (10, 50, 100):
            plan = plan_capture(rate, 200, objects(), (3, 1000 // rate), hybrid=True)
            self.assertEqual(plan["planned_sdo_requests_per_second"], 3 * rate)
            self.assertEqual(plan["planned_can_frames_per_second"], 7 * rate + 10)
        with self.assertRaises(ValueError):
            plan_capture(100, 400, objects(), hybrid=True)
        with self.assertRaises(ValueError):
            plan_capture(200, 200, objects(), hybrid=True)
        with self.assertRaises(ValueError):
            plan_capture(100, 201, objects(), hybrid=True)
        missing = objects()
        del missing[0x6078, 0]
        with self.assertRaises(ValueError):
            plan_capture(10, 200, missing, hybrid=True)

    def test_decode_and_reject(self):
        t = 2**32 + 3
        for f in (sdo(0, t, 0x6078, 0xfffe, cs=0x43),
                  sdo(0, t, 0x6078, 0xfffe, node=6),
                  sdo(0, t, 0x6064, 1234)):
            self.assertNotIn("current_raw", frame_row(f, 5, t, None, hybrid=True))
        r = frame_row(sdo(0, t, 0x6078, 0xfffe), 5, t, None, hybrid=True)
        self.assertEqual(r["current_raw"], -2)
        self.assertEqual(r["current_time_us"], t)
        abort = frame_row(sdo(0, t, 0x6078, 0x06020000, cs=0x80),
                          5, t, None, hybrid=True)
        self.assertNotIn("current_raw", abort)
        self.assertEqual(abort["sdo_abort_code"], 0x06020000)

    def test_export_and_missing_slots(self):
        start = 2**32 - 20
        mapping = pdo_maps(objects())
        frames = [
            Frame(0, start+100, 0x385, b"\xff"*4 + b"\x02\0\0\0"),
            sdo(1, start+200, 0x6078, 0xfffe),
            sdo(2, start+34000, 0x6079, 7986),
            sdo(3, start+67000, 0x2613, 0),
            Frame(4, start+100100, 0x385, b"\x01\0\0\0"*2),
        ]
        rows = [frame_row(f, 5, start, mapping.get(f.can_id), hybrid=True) for f in frames]
        first, second = hybrid_slots(rows, start, 10, 200, 5)
        self.assertEqual(first["all_signals_valid"], 1)
        self.assertEqual(first["position_raw"], -1)
        self.assertEqual(first["voltage_time_us"], start+34000)
        self.assertEqual(second["current_valid"], 0)
        self.assertNotIn("current_raw", second)
        with tempfile.TemporaryDirectory() as folder:
            p = Path(folder)
            quality = {**plan_capture(10, 200, objects(), hybrid=True),
                       "started_us": start, "ended_us": start+200000,
                       "terminal_reason": "COMPLETE", "mcu_frame_count": len(frames),
                       "mcu_capture_dropped_minimum": 0}
            export(p, 5, objects(), frames, [], [], {}, quality)
            q = json.loads((p/"acquisition_quality.json").read_text())
            self.assertFalse(q["hybrid_complete_data"])
            self.assertEqual(q["hybrid_missing_slots"]["current"], 1)
            with (p/"hybrid_samples.csv").open(newline="") as stream:
                row1, row2 = csv.DictReader(stream)
            self.assertEqual(row1["current_raw"], "-2")
            self.assertEqual(row2["current_raw"], "")
            self.assertEqual(row2["current_valid"], "0")
            self.assertEqual(int(row1["position_time_us"]), start+100)


if __name__ == "__main__":
    unittest.main()
