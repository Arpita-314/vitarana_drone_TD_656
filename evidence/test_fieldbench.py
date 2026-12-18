import unittest
from fieldbench import evaluate
H=b"pair_id,site,session,measurement,reference,measurement_sigma,reference_sigma,unit\n"
class FieldTests(unittest.TestCase):
    def test_metrics(self):
        r=evaluate(H+b"a,s,t,2,1,.1,.1,m\nb,s,t,0,1,.1,.1,m\n",2,"m")
        self.assertEqual((r["bias"],r["mae"],r["rmse"],r["n"]),(0,1,1,2))
    def test_empty(self):
        with self.assertRaises(ValueError):evaluate(H,2,"m")
    def test_unit(self):
        with self.assertRaises(ValueError):evaluate(H+b"a,s,t,2,1,.1,.1,cm\n",2,"m")
    def test_duplicate(self):
        line=b"a,s,t,2,1,.1,.1,m\n"
        with self.assertRaises(ValueError):evaluate(H+line+line,2,"m")
