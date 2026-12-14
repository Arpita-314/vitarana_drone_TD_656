"""Compare matched field measurements by country without pooling incompatible units."""
import csv,io,json,argparse
from pathlib import Path
from fieldbench import evaluate
def run(data,policies):
    reader=csv.DictReader(io.StringIO(data.decode("utf-8-sig"),newline=""))
    if not reader.fieldnames or len(set(reader.fieldnames))!=len(reader.fieldnames) or not {"country","modality","dataset_id","unit"}<=set(reader.fieldnames):raise ValueError("invalid header")
    groups={}
    for row in reader:
        if None in row or not all(row.get(k) for k in ("country","modality","dataset_id","unit")):raise ValueError("invalid row")
        key=(row["country"],row["modality"],row["dataset_id"],row["unit"])
        groups.setdefault(key,[]).append(row)
    if not groups:raise ValueError("no measurements")
    out=[]
    for (country,modality,dataset,unit),rows in sorted(groups.items()):
        policy=policies[modality]
        if policy["unit"]!=unit:raise ValueError("unit mismatch")
        b=io.StringIO(newline="");w=csv.DictWriter(b,fieldnames=reader.fieldnames);w.writeheader();w.writerows(rows)
        report=evaluate(b.getvalue().encode(),float(policy["tolerance"]),unit)
        out.append(dict(country=country,modality=modality,dataset_id=dataset,**report))
    return {"groups":out,"countries":sorted({g["country"] for g in out}),"limitations":"Agreement metrics only. No cross-country accuracy or superiority claim without independent ground truth and comparable protocols."}
def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument("pairs",type=Path);p.add_argument("policies",type=Path);p.add_argument("--output",required=True,type=Path);a=p.parse_args()
    a.output.write_text(json.dumps(run(a.pairs.read_bytes(),json.loads(a.policies.read_text())),indent=2,allow_nan=False)+"\n")
if __name__=="__main__":main()
