import os
import random
import unittest

from yer_istasyonu.protocol import FRAME_LEN, FlightData, StreamParser, crc16, pack, unpack

VECTORS = os.path.join(os.path.dirname(__file__), "..", "..", "firmware", "build", "vectors.txt")


def sample(seq=1, **kw):
    base = dict(seq=seq, t_ms=1234, lat_e7=397000000, lon_e7=-325000000, gps_alt_dm=9500,
                baro_alt_dm=45720, pressure_pa=57182, temp_cdeg=-1500, ax_mg=-500, ay_mg=3,
                az_mg=-7, vz_dms=-250, state=4, sats=9, fix=3, flags=0x0F)
    base.update(kw)
    return FlightData(**base)


class ProtocolTest(unittest.TestCase):
    def test_crc_check_value(self):
        self.assertEqual(crc16(b"123456789"), 0x29B1)

    def test_roundtrip(self):
        d = sample()
        f = pack(d)
        self.assertEqual(len(f), FRAME_LEN)
        self.assertEqual(unpack(f), d)
        self.assertAlmostEqual(d.baro_alt_m, 4572.0)
        self.assertEqual(d.state_name, "DROGUE")

    def test_bad_crc(self):
        f = bytearray(pack(sample()))
        f[10] ^= 0x40
        with self.assertRaises(ValueError):
            unpack(bytes(f))


class StreamParserTest(unittest.TestCase):
    def test_split_delivery(self):
        stream = b"".join(pack(sample(i)) for i in range(20))
        p = StreamParser()
        got = []
        for i in range(0, len(stream), 7):   # arbitrary UART chunking
            got += p.feed(stream[i:i + 7])
        self.assertEqual([d.seq for d in got], list(range(20)))
        self.assertEqual(p.lost, 0)

    def test_garbage_corruption_and_loss(self):
        rng = random.Random(3)
        stream = bytearray(b"\x00\xAA\x13\xAA")         # leading garbage incl. half sync
        for i in range(100):
            if i in (10, 11, 50):                        # 3 frames lost on air
                continue
            f = bytearray(pack(sample(i)))
            if i == 30:
                f[20] ^= 0x01                            # corrupted -> counted as lost
            if i % 17 == 0:
                stream += bytes(rng.randrange(256) for _ in range(3))
            stream += f
        p = StreamParser()
        got = p.feed(bytes(stream))
        seqs = [d.seq for d in got]
        self.assertNotIn(30, seqs)
        self.assertEqual(len(got), 96)
        self.assertEqual(p.lost, 4)
        self.assertEqual(p.crc_errors, 1)
        self.assertAlmostEqual(p.loss_pct, 4.0)

    def test_seq_wrap(self):
        p = StreamParser()
        p.feed(pack(sample(65534)) + pack(sample(65535)) + pack(sample(1)))
        self.assertEqual(p.lost, 1)   # seq 0 missing


@unittest.skipUnless(os.path.exists(VECTORS), "run 'make -C firmware vectors' first")
class CrossLanguageTest(unittest.TestCase):
    """Frames packed by the C firmware must decode to the same values in Python."""

    def test_vectors(self):
        names = ["seq", "t_ms", "lat_e7", "lon_e7", "gps_alt_dm", "baro_alt_dm", "pressure_pa",
                 "temp_cdeg", "ax_mg", "ay_mg", "az_mg", "vz_dms", "state", "sats", "fix", "flags"]
        n = 0
        with open(VECTORS) as fh:
            for line in fh:
                hexframe, *values = line.split()
                frame = bytes.fromhex(hexframe)
                expected = FlightData(**dict(zip(names, map(int, values))))
                self.assertEqual(unpack(frame), expected)
                self.assertEqual(pack(expected), frame)    # and Python packs identically
                n += 1
        self.assertGreater(n, 10)


if __name__ == "__main__":
    unittest.main()
