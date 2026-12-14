"""Evaluate already matched civilian field measurements; never synthesize missing data."""
import argparse,csv,hashlib,json,math,statistics
from pathlib import Path
from uncertainty import screen
FIELDS=("pair_id","site","session","measurement","reference","measurement_sigma","reference_sigma","unit")
def evaluate(data,tolerance,unit):
    if not math.isfinite(tolerance) or tolerance<=0: raise ValueError("invalid tolerance")
    rows=csv.DictReader(data.decode("utf-8-sig").splitlines())
    if not rows.fieldnames or len(set(rows.fieldnames))!=len(rows.fieldnames) or not set(FIELDS)<=set(rows.fieldnames): raise ValueError("missing or duplicate columns")
    results=[]; seen=set()
    for r in rows:
        key=r["pair_id"]
        if not key or key in seen or not r["site"] or not r["session"] or r["unit"]!=unit: raise ValueError("invalid pair identity or units")
        seen.add(key)
        m,ref,sm,sr=(float(r[k]) for k in FIELDS[3:7])
        rho=float(r.get("correlation") or 0);bias=float(r.get("bias_bound") or 0)
        advanced=screen(m,ref,sm,sr,tolerance,rho,bias)
        delta=m-ref
        if not math.isfinite(delta): raise ValueError("invalid difference")
        results.append(dict(pair_id=key,site=r["site"],session=r["session"],difference=delta,baseline="pass" if abs(delta)<=tolerance else "fail",**advanced))
    if not results: raise ValueError("no field pairs")
    ds=[r["difference"] for r in results]
    scale=max(map(abs,ds))
    rmse=scale*math.sqrt(statistics.fmean((x/scale)**2 for x in ds)) if scale else 0
    return dict(n=len(ds),unit=unit,tolerance=tolerance,input_sha256=hashlib.sha256(data).hexdigest(),bias=statistics.fmean(ds),mae=statistics.fmean(map(abs,ds)),rmse=rmse,counts={k:sum(r["decision"]==k for r in results) for k in ("pass","fail","inconclusive")},baseline_counts={k:sum(r["baseline"]==k for r in results) for k in ("pass","fail")},groups=len({(r["site"],r["session"]) for r in results}),results=results,limitations="Reference values are uncertain; these are agreement metrics, not classification accuracy or proof of independent provenance.")
def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument("pairs",type=Path);p.add_argument("--tolerance",type=float,required=True);p.add_argument("--unit",required=True);p.add_argument("--output",type=Path,required=True);a=p.parse_args()
    a.output.write_text(json.dumps(evaluate(a.pairs.read_bytes(),a.tolerance,a.unit),indent=2,allow_nan=False)+"\n")
if __name__=="__main__":main()
