"""Offline regression only; no new field measurements or uncertainty verdict.

Source: Vieira et al. (2021), Table 3, CC BY 4.0.
https://doi.org/10.5194/essd-13-3179-2021
https://essd.copernicus.org/articles/13/3179/2021/essd-13-3179-2021-t03.png
Signed X/Y/Z residuals in metres, transcribed from the published table.
No Table 4 values, no DSM, no fabricated measurement/reference pairs.
Run locally: cd evidence && python -m unittest test_cabo_verde_residuals
Local execution pending; this fixture does not satisfy release validation.
"""
import math
import unittest

ROWS = (
    (-.0218, -.0110, .0729),
    (-.1511, -.1224, -.0617),
    (-.0597, .0347, .2638),
    (-.0026, .0791, .0287),
    (-.0076, .0844, .1193),
    (.0286, .1193, -.0298),
    (.0671, .0423, -.0542),
    (-.0872, -.0194, -.1591),
    (-.0451, -.1036, .0280),
    (-.1162, -.3011, .2447),
    (.0567, .0098, -.1135),
    (.1900, .0138, .1076),
    (-.0011, .1119, .0940),
)


def aggregate(rows):
    """Single-pass signed residual aggregation, constant memory."""
    n = 0
    mean = [0.0] * 3
    m2 = [0.0] * 3
    for row in rows:
        if len(row) != 3 or not all(math.isfinite(x) and abs(x) <= 1e100 for x in row):
            raise ValueError("invalid residual")
        n += 1
        for i, x in enumerate(row):
            mean[i] += (x - mean[i]) / n
            m2[i] += (x*x - m2[i]) / n
    if not n:
        raise ValueError("no residuals")
    return n, mean, [math.sqrt(x) for x in m2]


class CaboVerdeRegression(unittest.TestCase):
    def test_published_summary(self):
        n, mean, rmse = aggregate(iter(ROWS))
        self.assertEqual(n, 13)
        for actual, expected in zip(mean, (-.0107, -.0045, .039)):
            self.assertAlmostEqual(actual, expected, delta=.00055)
        for actual, expected in zip(rmse, (.082, .107, .125)):
            self.assertAlmostEqual(actual, expected, delta=.00055)

    def test_empty(self):
        with self.assertRaises(ValueError):
            aggregate(iter(()))

    def test_nonfinite(self):
        with self.assertRaises(ValueError):
            aggregate(iter([(0., float("nan"), 0.)]))


if __name__ == "__main__":
    unittest.main()
