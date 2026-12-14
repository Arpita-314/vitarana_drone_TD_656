"""Batch evidence screening for civilian inspection exports."""
import csv, json, hashlib, io, math
from engine import verify

FIELDS=("asset_id","measurement","reference","measurement_sigma","reference_sigma","coverage")
def audit(data, tolerance=2.0, min_coverage=.95):
    if len(data)>5_000_000: raise ValueError("input exceeds 5 MB")
    if not math.isfinite(tolerance) or tolerance<=0 or not 0<min_coverage<=1:
        raise ValueError("invalid policy")
    reader=csv.DictReader(io.StringIO(data.decode("utf-8-sig"),newline=""))
    if not reader.fieldnames or len(set(reader.fieldnames))!=len(reader.fieldnames) or not set(FIELDS)<=set(reader.fieldnames):
        raise ValueError("missing or duplicate CSV columns")
    results=[]; seen=set()
    for row in reader:
        if len(results)>=10000: raise ValueError("maximum 10000 rows")
        asset=(row.get("asset_id") or "").strip()
        if not asset or asset in seen or len(asset)>200 or None in row:
            raise ValueError("invalid or duplicate asset identifier or malformed row")
        seen.add(asset)
        results.append({"asset_id":asset,**verify(row,tolerance,min_coverage)})
    if not results: raise ValueError("empty inspection")
    counts={k:sum(r["decision"]==k for r in results) for k in ("pass","fail","inconclusive")}
    return {"schema_version":"1","input_sha256":hashlib.sha256(data).hexdigest(),
            "policy":{"tolerance":tolerance,"min_coverage":min_coverage},
            "counts":counts,"results":results,
            "limitations":["Externally supplied reference, uncertainty and coverage are not independently validated.",
            "Assumes independent Gaussian errors; not a certification or authenticity proof."]}
def main():
    import argparse
    from pathlib import Path
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("csv"); p.add_argument("--tolerance",type=float,required=True)
    p.add_argument("--min-coverage",type=float,default=.95)
    p.add_argument("--output")
    a=p.parse_args()
    with open(a.csv,"rb") as f: data=f.read(5_000_001)
    report=json.dumps(audit(data,a.tolerance,a.min_coverage),indent=2,allow_nan=False)
    if a.output: Path(a.output).write_text(report+"\n",encoding="utf-8")
    else: print(report)
if __name__=="__main__": main()
