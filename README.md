# Vitarana
Independent civilian inspection measurement evidence screening. Research Edition 1.0 candidate.

The historical e-Yantra drone scripts remain in scripts/ and launch/. The new offline research application lives in evidence/.

## Quick start
Requires Python 3.10+ and no third-party packages.
```sh
cd evidence
python -m unittest -v
python benchmark.py
python audit.py sample_advanced.csv --tolerance 2
python server.py
```
Open http://127.0.0.1:8765 and select a CSV or the synthetic example. See evidence/RELEASE.md for the advanced input format and evidence/VALIDATION.md for the real-world evaluation protocol (the integration status in that earlier protocol is superseded by RELEASE.md).

The application compares measurements to supplied independent reference values, propagates random uncertainty and bounded bias, screens declared inspection coverage, and reports pass/fail/inconclusive. It does not control drones, certify inspections, independently authenticate data, or validate raw sensor imagery. Synthetic benchmark results are not field performance.
