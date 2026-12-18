import unittest
from coverage import assess
from uncertainty import interval,screen
class Extensions(unittest.TestCase):
    def test_duplicates(self):
        self.assertEqual(assess(["a","b"],[("a",1),("a",1),("z",1)])["coverage"],.5)
    def test_quality(self):
        self.assertEqual(assess(["a"],[("a",.7)])["missing"],["a"])
    def test_invalid_grid(self):
        with self.assertRaises(ValueError): assess(["a","a"],[])
    def test_correlation(self):
        self.assertEqual(interval(1,1,1,1,1),(0.,0.))
        self.assertGreater(interval(1,1,1,1,-1)[1],interval(1,1,1,1,0)[1])
    def test_bias(self):
        self.assertEqual(screen(0,0,.1,.1,2,bias_bound=2)["decision"],"inconclusive")
    def test_invalid(self):
        with self.assertRaises(ValueError): interval(0,0,1,1,2)
