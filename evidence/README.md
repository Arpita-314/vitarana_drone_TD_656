# Vitarana Evidence Engine v0.1

Independent offline screening of civilian inspection measurement evidence. This prototype compares a reported scalar measurement with an independent reference using a combined uncertainty interval and coverage gate. It does not control drones.

## Run
Python 3.10+; no third-party dependencies.

```sh
cd evidence
python -m unittest -v
python benchmark.py
```

## Decision model
The difference is measurement minus reference. Combined standard uncertainty is the root sum of squared uncertainties, assuming independent Gaussian errors. The nominal 95% interval is compared with a user-supplied tolerance. Pass means the whole interval lies within tolerance; fail means it lies entirely outside; otherwise the result is inconclusive. Missing data or inadequate coverage are inconclusive. Default tolerance 2 and coverage 0.95 are demonstration policy values, not industry standards. Units must match. Coverage is supplied externally and is not independently measured.

The benchmark compares the interval rule with a point-estimate baseline on seeded synthetic observations. It reports counts by known simulated bias and coverage. It is not a real-world validation; abstentions must be considered alongside false acceptances.

## Next validation gates
Collect paired civilian inspection and calibrated reference data; establish measurement-specific acceptance criteria; account for correlated and systematic errors; validate coverage independently; test across vendors and sites; publish held-out false acceptance, false rejection, abstention and calibration metrics. No certification, regulatory approval, or authenticity claims are made.
