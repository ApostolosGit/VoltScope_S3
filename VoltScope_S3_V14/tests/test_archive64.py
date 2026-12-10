import sys
import tempfile
import unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import archive64 as a


class Archive64Test(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.src, self.dst, self.out = [self.root / n for n in ('in.csv','out.pq64','back.csv')]

    def source(self, rows):
        self.src.write_text(','.join(a.COLUMNS) + '\n' + '\n'.join(rows) + '\n')

    def test_cross_32bit_roundtrip(self):
        indices = [2**32-1, 2**32, 2**32+1, 2**32+4]
        rows = [f'{i*100},-3276.8,3276.7' for i in indices]
        self.source(rows)
        a.pack(self.src, self.dst, 0)
        m = a.unpack(self.dst, self.out)
        self.assertEqual(m['last_index'], str(indices[-1]))
        self.assertEqual(m['missing_between_rows'], '2')
        self.assertEqual(m['integrity'], 'CRC_OK')
        self.assertEqual(self.src.read_text(), self.out.read_text())

    def test_above_js_integer_limit(self):
        self.source([f'{2**53+1},1.0,-0.1', f'{2**53+101},0.0,2.0'])
        a.pack(self.src, self.dst)
        self.assertEqual(a.verify(self.dst)['origin_us'], str(2**53+1))
        a.unpack(self.dst, self.out)
        self.assertEqual(self.src.read_text(), self.out.read_text())

    def test_uint64_max(self):
        self.source([f'{a.U64-100},1.0,2.0', f'{a.U64},3.0,4.0'])
        a.pack(self.src, self.dst)
        self.assertEqual(a.verify(self.dst)['last_time_us'], str(a.U64))

    def test_bad_rows_cleanup(self):
        for rows in (["0,1.0,2.0","0,1.0,2.0"], ["0,1.0,2.0","101,1.0,2.0"],
                     ["100,1.0,2.0","0,1.0,2.0"], ["0,1.01,2.0"], ["0,1.00000000000000000000000000000001,2.0"],
                     [f"{a.U64+1},1.0,2.0"], ["0,nan,1.0"], ["0,3276.8,0"],
                     ["0,1.0,2.0,3.0"], []):
            with self.subTest(rows=rows):
                self.source(rows)
                with self.assertRaises(ValueError):
                    a.pack(self.src, self.dst)
                self.assertFalse(self.dst.exists())

    def test_corruption_and_truncation(self):
        self.source(['0,1.0,2.0','100,3.0,4.0'])
        a.pack(self.src, self.dst)
        original = self.dst.read_bytes()
        for offset in (0, 8, 24, 34, len(original)-1):
            bad = bytearray(original); bad[offset] ^= 1
            self.dst.write_bytes(bad)
            with self.assertRaises(ValueError): a.unpack(self.dst, self.out)
            self.assertFalse(self.out.exists())
        for bad in (original[:-1], original+b'x'):
            self.dst.write_bytes(bad)
            with self.assertRaises(ValueError): a.verify(self.dst)

    def test_no_overwrite(self):
        self.source(['0,1.0,2.0'])
        self.dst.write_bytes(b'keep')
        with self.assertRaises(FileExistsError): a.pack(self.src, self.dst)
        self.assertEqual(self.dst.read_bytes(), b'keep')
        self.dst.unlink()
        a.pack(self.src, self.dst)
        self.out.write_bytes(b'keep')
        with self.assertRaises(FileExistsError): a.unpack(self.dst, self.out)
        self.assertEqual(self.out.read_bytes(), b'keep')


if __name__ == '__main__': unittest.main()
