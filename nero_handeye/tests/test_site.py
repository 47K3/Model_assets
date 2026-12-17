import io
from contextlib import redirect_stdout
import unittest
from unittest.mock import patch
from pathlib import Path
from tempfile import TemporaryDirectory

from nero_handeye.__main__ import configure, validate
from verify_points import verify, read_points, HEADER


class Acceptance(unittest.TestCase):
    def test_print(self):
        with patch("builtins.input",side_effect=["220","154","30","0",""]), redirect_stdout(io.StringIO()):
            self.assertEqual(validate(configure()),(9,6,0.022))
        with patch("builtins.input",side_effect=["220","152"]), redirect_stdout(io.StringIO()):
            with self.assertRaises(ValueError):
                configure()

    def test_3mm(self):
        with TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()):
            p = Path(tmp)/"test.csv"
            for x, bound, code in [("2.9","0.1",0), ("2.901","0.1",1), ("2.8","",3), ("3.001","",1)]:
                p.write_text(",".join(HEADER)+f"\nA,0,0,0,{x},0,0,{bound}\n",encoding="utf8")
                self.assertEqual(verify(read_points(p)),code)
            p.write_text(",".join(HEADER)+"\nA,0,0,0,nan,0,0,0.1\n",encoding="utf8")
            with self.assertRaises(ValueError):
                read_points(p)
