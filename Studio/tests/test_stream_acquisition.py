"""Phase 6 offline tests; never opens a real serial port."""
import base64
import csv
import json
from pathlib import Path
import struct
import tempfile
import unittest
from unittest.mock import patch
import zlib

from robot_studio import acquisition as aq
from robot_studio.communication.connection import Completion
from robot_studio.communication.protocol import ProtocolError


def records():
    def item(index, sub, value, width):
        return {"index": index, "subindex": sub, "value_unsigned": value, "returned_size": width}
    result = {}
    def add(index, sub, value, width):
        result[index, sub] = item(index, sub, value, width)
    for i, ms in enumerate((100, 0, 100, 0)):
        add(0x1800+i, 1, 0x185+0x100*i, 4)
        add(0x1800+i, 2, 255, 1)
        add(0x1800+i, 5, ms, 2)
    add(0x1a02, 0, 2, 1)
    add(0x1a02, 1, 0x60640020, 4)
    add(0x1a02, 2, 0x606c0020, 4)
    for index in aq.HYBRID_OBJECTS:
        add(index, 0, 0, 2)
    return result


def packet(token, first, rows):
    body = struct.pack("<II", token, first)
    for offset, ident, data in rows:
        body += struct.pack("<IH8s", offset, ident | (len(data)<<11), data)
    return "AQB,"+base64.b64encode(body+struct.pack("<I",zlib.crc32(body))).decode()


def sample_rows():
    rows = []
    for i in range(2):
        base = i*100000
        for n,index in enumerate(aq.HYBRID_OBJECTS):
            rows.append((base+n*33333+100, 0x585, b"\x4b"+index.to_bytes(2,"little")+b"\0"+b"\0"*4))
        rows.append((base+85000, 0x385, struct.pack("<ii",206699,0)))
    return rows


def aligned_sample_rows():
    rows=[]
    for i in range(2):
        anchor=8500+i*99994
        rows.append((anchor,0x385,struct.pack("<ii",206699,0)))
        for n,index in enumerate(aq.HYBRID_OBJECTS):
            rows.append((anchor+n*2500+300,0x585,b"\x4b"+index.to_bytes(2,"little")+b"\0"*5))
    return rows


class StreamTests(unittest.TestCase):
    def test_plan_60_seconds(self):
        for rate in (10,50,100):
            p=aq.plan_capture(rate,60000,records(),(3,1000//rate),hybrid=True,stream=True)
            self.assertEqual(p["planned_can_frames_per_second"],4*rate+20)
            self.assertLess(p["stream_uart_wire_fraction_estimate"],0.9)
        for rate, duration, timer in ((100,60001,(3,10)),(100,200,None),(100,200,(3,20)),(200,200,(3,5))):
            with self.assertRaises(ValueError):
                aq.plan_capture(rate,duration,records(),timer,hybrid=True,stream=True)
        r=records()
        r[0x1800,5]["value_unsigned"]=5
        with self.assertRaises(ValueError):
            aq.plan_capture(100,60000,r,(3,10),hybrid=True,stream=True)
        del r[0x1800,2]
        with self.assertRaises(ValueError):
            aq.plan_capture(100,60000,r,(3,10),hybrid=True,stream=True)

    def test_c_wire_vector_and_full_batch(self):
        line="AQB,KgAAAAcAAAAIAAAAhUMBAgMEBQYHCAoAAAAFDwUAAAAAAAAA6a0u9g=="
        frames=aq.decode_stream_batch(line,42,7,4294967290,200)
        self.assertEqual(frames,[aq.Frame(7,4294967298,0x385,bytes(range(1,9))),
                                 aq.Frame(8,4294967300,0x705,b"\5")])
        full=packet(42,0,[(i,0x385,b"12345678") for i in range(7)])
        self.assertEqual(len(full)+2,154)
        self.assertEqual(len(aq.decode_stream_batch(full,42,0,2**32,200)),7)
        with self.assertRaises(ProtocolError):
            aq.decode_stream_batch(full,43,0,2**32,200)
        with self.assertRaises(ProtocolError):
            aq.decode_stream_batch(full,42,1,2**32,200)
        with self.assertRaises(ProtocolError):
            aq.decode_stream_batch(full,42,0,2**32,200,2**32+1)
        broken = bytearray(base64.b64decode(full[4:]))
        broken[-1] ^= 1
        with self.assertRaises(ProtocolError):
            aq.decode_stream_batch("AQB,"+base64.b64encode(broken).decode(),42,0,2**32,200)
        with self.assertRaises(ProtocolError):
            aq.decode_stream_batch(packet(42,0,[(200000,0x385,b"1")]),42,0,2**32,200)

    def test_terminal_total_above_ring(self):
        status=["AQ_STATUS","4294967290","4354967290","24600","0","COMPLETE","6146","100","10","10","VERIFIED"]
        self.assertEqual(aq.decode_status(status,stream=True)["mcu_frame_count"],24600)
        with self.assertRaises(ProtocolError):
            aq.decode_status(status)

    def test_cli_stream_complete_and_gap(self):
        for gap, aligned in ((False,False),(True,False),(False,True),(True,True)):
            with self.subTest(gap=gap, aligned=aligned), tempfile.TemporaryDirectory() as tmp:
                output=Path(tmp)/"capture"
                origin=2**32-20
                class Fake:
                    def __init__(self, log):
                        self.log=log
                        self.pending=False
                        self.connected=True
                        self.capabilities={"AQ1"}
                        self.result=None
                        self.id=40
                        self.token=None
                    def connect(self, port):
                        self.result=Completion(None)
                    def close(self):
                        self.connected=False
                    def request(self, command, parser, timeout):
                        self.id+=1
                        line=command(self.id)
                        self.log("> "+line)
                        self.verb=line.split(",")[0]
                        self.pending=True
                        if self.verb==("AQ_ALIGN" if aligned else "AQ_STREAM"):
                            self.token=self.id
                            self.result=Completion(["AQ_STREAM_READY",str(origin)])
                        elif self.verb=="AQ_STREAM_PING":
                            self.result=Completion(["AQ_STREAM_STATE","0","8","8","7","0","0","0","73","0","0"])
                        elif self.verb=="AQ_STATUS":
                            self.result=Completion(["AQ_STATUS",str(origin),str(origin+200000),"8","0","COMPLETE",
                                                    "6146","100","100","100","VERIFIED"])
                        else:
                            self.result=Completion(["AQ_OK"])
                    def poll(self):
                        if self.pending and self.verb=="AQ_STREAM_PING":
                            rows=aligned_sample_rows() if aligned else sample_rows()
                            self.log(packet(self.token,0,rows[:7]))
                            self.log(packet(self.token,8 if gap else 7,rows[7:]))
                        value,self.result=self.result,None
                        self.pending=False
                        return value
                def survey(_read, _node, objects):
                    objects.update(records())
                with patch.object(aq,"Connection",Fake),patch.object(aq,"survey",survey):
                    code=aq.run("FAKE",5,output,capture=True,hybrid=True,stream=True,rate=10,
                                duration_ms=200,timer=(3,100),torque_inhibited=True,aligned=aligned)
                quality=json.loads((output/"acquisition_quality.json").read_text())
                self.assertEqual(code,int(gap))
                self.assertEqual(quality["hybrid_complete_data"],not gap)
                self.assertEqual(len((output/"stream_frames.jsonl").read_text().splitlines()),7 if gap else 8)
                with (output/"hybrid_samples.csv").open(newline="") as file:
                    self.assertEqual(len(list(csv.DictReader(file))),2)
                if not gap:
                    self.assertEqual(quality["stream_peak_ring_frames"],7)


if __name__=="__main__":
    unittest.main()
