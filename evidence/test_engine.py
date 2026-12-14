import unittest
from engine import verify
from benchmark import run

class Tests(unittest.TestCase):
    def obs(self, m=50, sigma=.1, coverage=1):
        return dict(measurement=m, reference=50, measurement_sigma=sigma,reference_sigma=.1,coverage=coverage)
    def test_pass(self): self.assertEqual(verify(self.obs())["decision"],"pass")
    def test_fail(self): self.assertEqual(verify(self.obs(55))["decision"],"fail")
    def test_overlap(self): self.assertEqual(verify(self.obs(52))["decision"],"inconclusive")
    def test_coverage(self): self.assertEqual(verify(self.obs(coverage=.5))["decision"],"inconclusive")
    def test_missing(self): self.assertEqual(verify({})["decision"],"inconclusive")
    def test_nan(self): self.assertEqual(verify(self.obs(float("nan")))["decision"],"inconclusive")
    def test_negative_sigma(self): self.assertEqual(verify(self.obs(sigma=-1))["decision"],"inconclusive")
    def test_policy(self):
        with self.assertRaises(ValueError): verify(self.obs(),tolerance=0)
    def test_reproducibility(self):
        self.assertEqual(run(),run())
        self.assertEqual(sum(sum(x.values()) for x in run()["engine"].values()),2000)

if __name__=="__main__": unittest.main()
