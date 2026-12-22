import io
from decimal import Decimal
import json
from contextlib import redirect_stdout
import unittest
from unittest.mock import patch
from pathlib import Path
from tempfile import TemporaryDirectory

from nero_handeye.__main__ import configure, validate, update_board
from verify_points import verify, read_points, HEADER


class Acceptance(unittest.TestCase):
    def test_print(self):
        with patch("builtins.input",side_effect=["220","154","30","0",""]), redirect_stdout(io.StringIO()):
            self.assertEqual(validate(configure()),(9,6,(0.022,0.022)))
        with patch("builtins.input",side_effect=["220","152"]), redirect_stdout(io.StringIO()):
            with self.assertRaises(ValueError):
                configure()

    def test_measured_defaults_and_legacy_files(self):
        with patch("builtins.input", side_effect=["", "", "30", "0", ""]), redirect_stdout(io.StringIO()):
            cfg = configure()
        self.assertNotIn("square_mm", cfg)
        self.assertEqual(cfg["measured_pitch_mm"], [219/10, 153/7])
        expected = validate(cfg)
        self.assertEqual(expected[:2], (9, 6))
        self.assertAlmostEqual(expected[2][0], 0.0219, places=12)
        self.assertAlmostEqual(expected[2][1], 0.153/7, places=12)
        self.assertEqual(validate(dict(cfg, square_mm=(21.9 + 153/7)/2)), expected)
        for invalid in ([], [22], [22, 0], [21.9, float("nan")], [22, 20], 22):
            with self.assertRaises(ValueError):
                validate(dict(cfg, measured_pitch_mm=invalid))
        del cfg["measured_pitch_mm"]
        self.assertEqual(validate(dict(cfg, square_mm=22)), (9, 6, (0.022, 0.022)))

    def test_update_existing_site(self):
        with TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()):
            path = Path(tmp) / "site.json"
            old = dict(inner_cols=9, inner_rows=6, square_mm=22, opening_mm=42,
                       base_height_mm=8, boxes_mm=[[0, 1, 2, 3, 4, 5]], namespace="/nero",
                       image="/image", info="/info", measured_pitch_mm=[22, 22])
            path.write_text(json.dumps(old), encoding="utf8")
            with self.assertRaises(ValueError):
                update_board(path, 219, 150)
            self.assertEqual(json.loads(path.read_bytes()), old)
            update_board(path, 219, 153)
            update_board(path, 219, 153)
            self.assertEqual(json.loads((Path(tmp)/"site.json.bak").read_bytes()), old)
            del old["square_mm"]
            self.assertEqual(json.loads(path.read_bytes()), dict(old, measured_pitch_mm=[21.9, 153/7]))

    def test_point_report_and_explicit_limit(self):
        with TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()):
            p = Path(tmp)/"test.csv"
            for x, bound, code in [("2.9","0.1",0), ("2.901","0.1",1), ("2.8","",3), ("3.001","",1)]:
                p.write_text(",".join(HEADER)+f"\nA,0,0,0,{x},0,0,{bound}\n",encoding="utf8")
                points = read_points(p)
                self.assertEqual(verify(points), 0)
                self.assertEqual(verify(points, Decimal("3")), code)
            for limit in ("NaN", "Infinity", "-1", "0"):
                with self.assertRaises(ValueError):
                    verify(points, Decimal(limit))
            p.write_text(",".join(HEADER)+"\nA,0,0,0,nan,0,0,0.1\n",encoding="utf8")
            with self.assertRaises(ValueError):
                read_points(p)
