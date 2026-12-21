"""Offline tests for native Mode 1/3 recording and loss accounting."""
import unittest
from robot_studio.communication.protocol import mode_command, ProtocolError
from robot_studio.modules.experiments.telemetry import firmware_sample, OBSERVATION_WIDTHS
from robot_studio.modules.experiments.analysis import calculate


def row(sequence, reference_age=1000, mode=1):
    values = (99, sequence, 5, mode, 3, 1, 2**32+100000+sequence*55000,
              400, 300, 200, 0, reference_age, 0xFFFFFFFE, 0xFFFD, 0x437,
              7986, 0xFFFFFFFC, 0)
    line = "STUDIO_TEL,1," + "".join(f"{v:0{w}x}" for v, w in zip(values, OBSERVATION_WIDTHS))
    return firmware_sample("run", 5, mode, 99, line, 1000000000+sequence*55000000, 0).row()


class DynamicObservation(unittest.TestCase):
    def test_wire_opt_in(self):
        self.assertEqual(mode_command(1,"STATUS",observation_token=99,observation_rate=20),
                         "MODE_STATUS,1,99,20")
        self.assertEqual(mode_command(1,"STATUS",observation_token=99),"MODE_STATUS,1,99")
        for kwargs in ({"observation_rate":20}, {"observation_token":99,"observation_rate":50}):
            with self.assertRaises(ProtocolError):
                mode_command(1,"STATUS",**kwargs)

    def test_signed_values_and_missing_current(self):
        r = row(0)
        self.assertEqual(r["actual_position"],-2)
        self.assertEqual(r["actual_velocity"],-3)
        self.assertEqual(r["target_position"],-4)
        self.assertIsNone(r["current_raw"])
        self.assertEqual(r["voltage_time_us"]-r["position_time_us"],400)
        self.assertIsNone(row(0,reference_age=100)["target_position"])
        self.assertIsNone(row(0,reference_age=100,mode=3)["reference_velocity"])

    def test_quality(self):
        config = {"mode":1,"native_observation_target_hz":20}
        result = {"state":"completed","reason":"NONE","authoritative":True}
        footer = {"type":"STUDIO_TEL_END","host_monotonic_ns":2000000000,
                  "fields":{"attempted":"3","dropped":"0","token":"99"}}
        for rows,events,expected in (([row(i) for i in range(3)],[footer],True),
                                     ([row(0),row(2)],[footer],False),
                                     ([row(i) for i in range(3)],[],False),
                                     ([row(0),row(1),row(1)],[footer],False)):
            with self.subTest(expected=expected, rows=len(rows)):
                q=calculate(rows,events,result,config)["dynamic_capture_quality"]
                self.assertEqual(q["all_groups_received"],expected)


if __name__ == "__main__":
    unittest.main()
