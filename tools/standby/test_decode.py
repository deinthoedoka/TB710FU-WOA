#!/usr/bin/env python3
import unittest
import decode_snapshots as d

def sample(count=3, accum=100, tag=b"cxsd"):
    buf = d.HEADER.pack(d.MAGIC, d.VERSION, d.SIZE, d.NREC, 10, 20+count)
    for name in (tag, b"aosd", b"ddr "):
        buf += d.RECORD.pack(int.from_bytes(name,"little"), count, 70, 80, accum)
    buf+=d.RECORD.pack(0x73737061,count,70,80,accum)
    buf+=d.struct.pack('<8I',0,32,0,4<<16,1<<24,(16<<27)|(7<<12),127,0)
    buf+=bytes(624)
    assert len(buf) == d.SIZE
    return buf

class TestSnapshot(unittest.TestCase):
    def test_layout(self):
        r = d.parse(sample())
        self.assertEqual(r["records"][0]["tag"], "cxsd")
        self.assertEqual(r["records"][0]["count"], 3)
        self.assertEqual(r["records"][0]["accumulated_raw"], 100)
    def test_deltas(self):
        z = d.compare(d.parse(sample()), d.parse(sample(5, 170)))
        self.assertEqual(z["deltas"][0]["count_delta"], 2)
        self.assertEqual(z["deltas"][0]["accumulated_ticks_delta"], 70)
    def test_reset(self):
        z = d.compare(d.parse(sample()), d.parse(sample(1, 4)))
        self.assertIsNone(z["deltas"][0]["count_delta"])
    def test_bad_tag(self):
        z = d.compare(d.parse(sample()), d.parse(sample(5, 150, b"\0\0\0\0")))
        self.assertIsNone(z["deltas"][0]["accumulated_ticks_delta"])
    def test_apss_missing(self):
        data=bytearray(sample(6))
        data[160]=7
        obj=d.parse(data)
        self.assertNotIn('count',obj['records'][3])
        self.assertIsNone(d.compare(d.parse(sample()),obj)['deltas'][3]['count_delta'])
    def test_bank(self):
        data=bytearray(sample())
        data[244]=data[252]=1
        data[304]=45
        self.assertEqual(d.parse(data)['banks'][3]['commands'][0]['address'],'0x2d')
        data[252]=0
        with self.assertRaises(ValueError): d.parse(data)
    def test_no_bank(self):
        data=bytearray(sample())
        data[168]=1
        data[184]=0
        self.assertEqual(d.parse(data)['banks'],[])
    def test_bad_header(self):
        with self.assertRaises(ValueError):
            d.parse(b"\0" * d.SIZE)
        with self.assertRaises(ValueError):
            d.parse(b"short")

if __name__ == "__main__":
    unittest.main()
