# End-to-end local prototype
From the repository root:
```
cd evidence
python -m unittest -v
python benchmark.py
python audit.py sample.csv --tolerance 2 --output report.json
python server.py
```
Open http://127.0.0.1:8765. Select the synthetic sample or a CSV using the sample header. All values must share units. The API accepts POST /verify?tolerance=2&coverage=.95 with Content-Type: text/csv. Reports contain input SHA-256, policy, counts and per-asset decisions. The digest identifies the uploaded bytes; it does not authenticate their source. Browser processing uses the local server, not a cloud service. The server is a local development tool, not internet-facing infrastructure. No real-world validation has been performed. Coverage and reference provenance must be established separately. No license for original repository code is inferred.
