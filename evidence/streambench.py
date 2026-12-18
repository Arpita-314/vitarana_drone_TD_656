"""Offline single-pass paired-measurement screening, standard library only."""
import argparse, csv, gzip, hashlib, json, math, sys
from contextlib import nullcontext
MAX_LINE = 16384
FIELDS = ('pair_id','measurement','reference','measurement_sigma','reference_sigma','unit')

def records(stream):
    while True:
        raw = stream.readline(MAX_LINE + 1)
        if not raw: return
        if len(raw) > MAX_LINE: raise ValueError('record exceeds 16 KiB')
        yield raw

def evaluate(stream, tolerance, unit):
    if not math.isfinite(tolerance) or not 0 < tolerance <= 1e100 or not unit:
        raise ValueError('invalid policy')
    lines=iter(records(stream)); digest=hashlib.sha256()
    def parse(raw, encoding='utf-8'):
        digest.update(raw)
        return next(csv.reader([raw.decode(encoding)], strict=True))
    header=parse(next(lines,b''),'utf-8-sig')
    if len(set(header))!=len(header) or not set(FIELDS)<=set(header): raise ValueError('invalid header')
    n=0; mean=mae=m2=0.; previous=None
    counts=dict(pass_=0,fail=0,inconclusive=0); baseline=dict(pass_=0,fail=0)
    for raw in lines:
        values=parse(raw)
        if len(values)!=len(header): raise ValueError('malformed row')
        r=dict(zip(header,values)); key=r['pair_id']
        if not key or (previous is not None and key<=previous) or r['unit']!=unit:
            raise ValueError('pair IDs must be unique and strictly sorted; units must match')
        previous=key
        m,ref,sm,sr=(float(r[k]) for k in FIELDS[1:5]); rho=float(r.get('correlation') or 0); b=float(r.get('bias_bound') or 0)
        if not all(math.isfinite(x) and abs(x)<=1e100 for x in (m,ref,sm,sr,rho,b)) or min(sm,sr)<=0 or not -1<=rho<=1 or b<0:
            raise ValueError('invalid measurement or uncertainty')
        d=m-ref; u=math.hypot(sm-sr, math.sqrt(2*(1-rho))*math.sqrt(sm)*math.sqrt(sr)); margin=1.959963984540054*u+b
        lo,hi=d-margin,d+margin
        decision='pass_' if lo>=-tolerance and hi<=tolerance else 'fail' if lo>tolerance or hi< -tolerance else 'inconclusive'
        counts[decision]+=1; baseline['pass_' if abs(d)<=tolerance else 'fail']+=1
        n+=1; mean+=(d-mean)/n; mae+=(abs(d)-mae)/n; m2+=(d*d-m2)/n
    if not n: raise ValueError('no pairs')
    return dict(n=n,unit=unit,tolerance=tolerance,bias=mean,mae=mae,rmse=math.sqrt(max(0,m2)),counts={'pass':counts['pass_'],'fail':counts['fail'],'inconclusive':counts['inconclusive']},baseline_counts={'pass':baseline['pass_'],'fail':baseline['fail']},uncompressed_sha256=digest.hexdigest(),limitations='Paired scalar agreement only; reference provenance and uncertainty must be independently established.')

def main():
    p=argparse.ArgumentParser(description=__doc__); p.add_argument('input'); p.add_argument('--unit',required=True); p.add_argument('--tolerance',required=True,type=float); a=p.parse_args()
    f=nullcontext(sys.stdin.buffer) if a.input=='-' else gzip.open(a.input,'rb') if a.input.endswith('.gz') else open(a.input,'rb')
    with f as stream: print(json.dumps(evaluate(stream,a.tolerance,a.unit),indent=2,allow_nan=False))
if __name__=='__main__': main()
