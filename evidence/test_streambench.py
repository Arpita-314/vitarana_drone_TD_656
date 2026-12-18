import io, unittest
from streambench import evaluate, MAX_LINE
H=b'pair_id,measurement,reference,measurement_sigma,reference_sigma,unit\n'
class Tests(unittest.TestCase):
    def test_metrics(self):
        r=evaluate(io.BytesIO(H+b'a,2,1,.1,.1,m\nb,0,1,.1,.1,m\n'),2,'m')
        self.assertEqual((r['n'],r['bias'],r['mae'],r['rmse']),(2,0,1,1))
    def test_duplicates(self):
        with self.assertRaises(ValueError): evaluate(io.BytesIO(H+b'a,2,1,.1,.1,m\n'*2),2,'m')
    def test_bound(self):
        with self.assertRaises(ValueError): evaluate(io.BytesIO(H+b'x'*(MAX_LINE+1)),2,'m')
    def test_wrong_unit(self):
        with self.assertRaises(ValueError): evaluate(io.BytesIO(H+b'a,2,1,.1,.1,cm\n'),2,'m')
    def test_empty(self):
        with self.assertRaises(ValueError): evaluate(io.BytesIO(H),2,'m')
    def test_nonfinite(self):
        with self.assertRaises(ValueError): evaluate(io.BytesIO(H+b'a,nan,1,.1,.1,m\n'),2,'m')
