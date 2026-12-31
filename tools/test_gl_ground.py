#!/usr/bin/env python3
"""End-to-end test: Python ground tool  <->  real C node (firmware/build/sim_node).
Run `make -C firmware test` (builds the simulator first)."""
import os, sys, unittest, hashlib
sys.path.insert(0, os.path.dirname(__file__))
import gl_ground as g

SIM = os.path.join(os.path.dirname(__file__), "..", "firmware", "build", "sim_node")
KEY = b"GLADIOLUS-TEST-1"
T0 = 1800000000

class Vectors(unittest.TestCase):
    def test_crc(self):
        self.assertEqual(g.crc16(b"123456789"), 0x906E)
        self.assertEqual(g.crc32(b"123456789"), 0xCBF43926)
    def test_hdlc_ax25_roundtrip(self):
        info = bytes([0x7E, 0x7D, 1, 2, 3])
        enc = g.hdlc_encode(g.ax25_build("GLAD1", 3, "GND1", 0, info))
        [frame] = g.HdlcRx().feed(b"\x55" + enc + enc)[:1]
        self.assertEqual(g.ax25_parse(frame), ("GLAD1", 3, "GND1", 0, info))
    def test_golden_ping_frame(self):
        # Frozen on-the-wire bytes (hand-verified: 'G'<<1=8e 'L'<<1=98 ... SSID byte 0x60|ssid<<1|last, 03 f0, cmd, seq, FCS lo/hi)
        f = g.hdlc_encode(g.ax25_build("GLAD1", 3, "GND1", 0, bytes([g.CMD["PING"], 1])))
        self.assertEqual(f.hex(), "7e8e9882886240668e9c886240406103f00101bb167e")

class EndToEnd(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if not os.path.exists(SIM): raise unittest.SkipTest("build firmware/build/sim_node first (make -C firmware)")
    def setUp(self):
        self.t = g.SimTransport(SIM); self.link = g.Link(self.t, KEY)
        self.t.cmd("TIME %d" % T0); self.link.counter = 0
    def tearDown(self): self.t.close()
    def login(self): self.link.auth()

    def test_auth_required_and_replay(self):
        self.link.ping()
        with self.assertRaises(g.GroundError) as c: self.link.list_files()
        self.assertEqual(c.exception.code, 19)
        self.login()
        self.assertEqual(self.link.list_files(), [])
        wrong = g.Link(self.t, b"wrong-key-wrong!"); wrong.counter = 10**9
        with self.assertRaises(g.GroundError) as c: wrong.auth()
        self.assertEqual(c.exception.code, 19)

    def test_upload_list_delete(self):
        self.login()
        data = hashlib.sha256(b"seed").digest() * 40          # 1280 B, several chunks
        self.assertEqual(self.link.upload("earth.bmp", data), "upload earth.bmp succeeded")
        self.assertEqual(self.link.list_files(), [("earth.bmp", 1280)])
        with self.assertRaises(g.GroundError) as c: self.link.upload("big.bmp", b"x" * (g.MAX_UPLOAD + 1))
        self.assertEqual(c.exception.code, 17)
        self.assertEqual(self.link.delete("earth.bmp"), "earth.bmp deleted")
        with self.assertRaises(g.GroundError) as c: self.link.delete("earth.bmp")
        self.assertEqual(c.exception.code, 1)

    def test_queue_and_scheduled_broadcast(self):
        self.login()
        for n in ("a.bmp", "b.bmp"): self.t.cmd("FILE %s 64" % n)
        self.assertEqual(self.link.queue_list(), [])                         # "queue is empty"
        with self.assertRaises(g.GroundError) as c: self.link.tx_now()
        self.assertEqual(c.exception.code, 5)
        self.assertEqual(self.link.queue_add("a.bmp"), 1)
        self.assertEqual(self.link.queue_add("b.bmp"), 2)
        with self.assertRaises(g.GroundError) as c: self.link.queue_add("nope.bmp")
        self.assertEqual(c.exception.code, 11)
        self.assertEqual(self.link.queue_list(), [(1, "a.bmp"), (2, "b.bmp")])
        for s, e, code in [(T0 - 5, T0 + 50, 8), (T0 + 50, T0 + 10, 15), (T0 + 16 * 86400, T0 + 16 * 86400 + 5, 9),
                           (T0 + 5, T0 + 5 + 11 * 86400, 16)]:
            with self.assertRaises(g.GroundError) as c: self.link.tx_at(s, e)
            self.assertEqual(c.exception.code, code, (s, e))
        self.link.tx_at(T0 + 3, T0 + 20)
        self.assertEqual(self.link.status()["state"], "armed")
        for _ in range(8): self.t.cmd("TIME %d" % (T0 + _ + 1)); self.t.cmd("STEP")
        st = self.t.cmd("STATE")
        self.assertIn("a.bmp", st); self.assertEqual(self.link.status()["state"], "active")
        with self.assertRaises(g.GroundError) as c: self.link.queue_clear()
        self.assertEqual(c.exception.code, 18)
        self.link.tx_stop(); self.link.queue_clear()
        self.assertEqual(self.link.queue_list(), [])

if __name__ == "__main__":
    unittest.main(verbosity=1)
