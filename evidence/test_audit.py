import unittest
from pathlib import Path
from audit import audit
class AuditTests(unittest.TestCase):
    def test_sample(self):
        data=Path(__file__).with_name("sample.csv").read_bytes()
        r=audit(data)
        self.assertEqual(r["counts"],{"pass":1,"fail":1,"inconclusive":1})
        self.assertEqual(r,audit(data))
    def test_bad_header(self):
        with self.assertRaises(ValueError): audit(b"x,y\n1,2")
    def test_duplicate(self):
        data=Path(__file__).with_name("sample.csv").read_bytes()
        with self.assertRaises(ValueError): audit(data+data.splitlines()[1]+b"\n")
    def test_policy(self):
        with self.assertRaises(ValueError): audit(b"",float("nan"))
    def test_empty(self):
        with self.assertRaises(ValueError): audit(Path(__file__).with_name("sample.csv").read_bytes().splitlines()[0])
if __name__=="__main__": unittest.main()
