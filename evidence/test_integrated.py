import unittest
from audit import audit
HEADER="asset_id,measurement,reference,measurement_sigma,reference_sigma,coverage,correlation,bias_bound,expected_cells,observed_cells\n"
def row(s): return audit((HEADER+s+"\n").encode())["results"][0]
class IntegratedTests(unittest.TestCase):
    def test_cells_override(self):
        r=row("A,50,50,.1,.1,1,0,0,a|b,a:1")
        self.assertEqual(r["decision"],"inconclusive");self.assertEqual(r["cell_coverage"]["coverage"],.5)
    def test_complete(self):
        self.assertEqual(row("A,50,50,.1,.1,0,0,0,a|b,a:1|b:1")["decision"],"pass")
    def test_bias(self):
        self.assertEqual(row("A,50,50,.1,.1,1,0,2,,")["decision"],"inconclusive")
    def test_bad_rho(self):
        self.assertEqual(row("A,50,50,.1,.1,1,2,0,,")["decision"],"inconclusive")
    def test_missing_expected(self):
        self.assertEqual(row("A,50,50,.1,.1,1,0,0,,a:1")["decision"],"inconclusive")
    def test_correlation(self):
        self.assertEqual(row("A,50,50,1,1,1,1,0,,")["decision"],"pass")
