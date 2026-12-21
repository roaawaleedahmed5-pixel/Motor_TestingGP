"""PDO-anchored stationary acquisition tests (no real serial port)."""
import unittest

from robot_studio import acquisition as aq
from test_stream_acquisition import records, aligned_sample_rows


def decoded(rows):
    return [aq.frame_row(aq.Frame(i, t+2**32, cob, data), 5, 2**32,
                         aq.pdo_maps(records()).get(cob), hybrid=True)
            for i, (t, cob, data) in enumerate(rows)]


class AlignedTests(unittest.TestCase):
    def test_plan_and_mapping(self):
        p=aq.plan_capture(100,10000,records(),(3,10),hybrid=True,stream=True,aligned=True)
        self.assertEqual(p["capture_window_limit_ms"],10020)
        self.assertEqual(p["aligned_max_receive_skew_us"],7500)
        for time in (60000,59990):
            with self.assertRaises(ValueError):
                aq.plan_capture(100,time,records(),(3,10),hybrid=True,stream=True,aligned=True)
        r=records()
        r[0x1a02,2]["value_unsigned"]=0x606c0010
        with self.assertRaises(ValueError):
            aq.plan_capture(100,200,r,(3,10),hybrid=True,stream=True,aligned=True)
        with self.assertRaises(ValueError):
            aq.plan_capture(100,200,records(),(3,10),hybrid=True,aligned=True)

    def test_real_anchor_and_timestamps(self):
        slots, errors=aq.aligned_slots(decoded(aligned_sample_rows()),2**32,10,200,5)
        self.assertFalse(errors)
        self.assertTrue(all(x["all_signals_valid"] for x in slots))
        self.assertEqual(slots[0]["anchor_time_us"],2**32+8500)
        self.assertEqual(slots[1]["anchor_time_us"],2**32+108494)
        self.assertEqual(slots[0]["receive_skew_us"],5300)
        self.assertEqual(slots[0]["current_time_us"],2**32+8800)

    def test_bad_order_missing_extra_and_late(self):
        rows=aligned_sample_rows()
        for bad in (rows[1:], rows[:2]+rows[3:], rows[:2]+[rows[1]]+rows[2:],
                    rows[:3]+[(rows[3][0]+3000,*rows[3][1:])]+rows[4:],
                    rows+[rows[-1]]):
            slots,errors=aq.aligned_slots(decoded(bad),2**32,10,200,5)
            self.assertTrue(errors or not all(x["all_signals_valid"] for x in slots))
        slots,errors=aq.aligned_slots(decoded(rows[:2]),2**32,10,200,5)
        self.assertEqual(slots[0]["voltage_valid"],0)
        self.assertNotIn("voltage_raw",slots[0])
        self.assertIsNone(slots[1]["anchor_time_us"])
        self.assertEqual(slots[1]["position_valid"],0)

    def test_drift_across_nominal_bins(self):
        rows=[]
        template=aligned_sample_rows()[:4]
        for i in range(1000):
            for t,cob,data in template:
                rows.append((t+i*9994,cob,data))
        slots,errors=aq.aligned_slots(decoded(rows),2**32,100,10000,5)
        self.assertFalse(errors)
        self.assertEqual(sum(s["all_signals_valid"] for s in slots),1000)
        self.assertEqual(slots[-1]["receive_skew_us"],5300)


if __name__=="__main__":
    unittest.main()
