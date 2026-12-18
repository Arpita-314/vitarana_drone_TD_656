"""Fetch public Zenodo record metadata and explicitly selected files.
No automatic license inference or raw-data redistribution."""
import argparse,hashlib,json,os,tempfile,urllib.request
from pathlib import Path
from urllib.parse import urlparse
MAX_META=5_000_000
def fetch(url,limit):
    with urllib.request.urlopen(url,timeout=30) as r:
        if urlparse(r.geturl()).scheme!="https" or urlparse(r.geturl()).hostname!="zenodo.org": raise ValueError("unexpected redirect")
        data=r.read(limit+1)
    if len(data)>limit: raise ValueError("response exceeds limit")
    return data
def manifest(record):
    if not record.isdecimal(): raise ValueError("numeric record required")
    data=fetch("https://zenodo.org/api/records/"+record,MAX_META)
    meta=json.loads(data)
    if str(meta["id"])!=record: raise ValueError("record mismatch")
    return {"record":record,"metadata_sha256":hashlib.sha256(data).hexdigest(),"license":meta.get("metadata",{}).get("license"),"title":meta.get("metadata",{}).get("title"),"files":[{"key":f["key"],"size":f["size"],"checksum":f.get("checksum"),"url":f["links"]["self"]} for f in meta.get("files",[])]}
def acquire(m,key,dest,limit):
    matches=[f for f in m["files"] if f["key"]==key]
    if len(matches)!=1: raise ValueError("unknown or ambiguous file")
    f=matches[0]; url=f["url"]; p=urlparse(url)
    if p.scheme!="https" or p.hostname!="zenodo.org" or not 0<=f["size"]<=limit: raise ValueError("invalid source or size")
    checksum=f.get("checksum") or ""
    if not checksum.startswith("md5:"): raise ValueError("unsupported provider checksum")
    data=fetch(url,limit)
    if len(data)!=f["size"] or hashlib.md5(data,usedforsecurity=False).hexdigest()!=checksum[4:]: raise ValueError("provider integrity mismatch")
    dest=Path(dest)
    with dest.open("xb") as out:out.write(data)
    return {"record":m["record"],"key":key,"bytes":len(data),"sha256":hashlib.sha256(data).hexdigest(),"provider_checksum":checksum}
def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument("record");p.add_argument("--file");p.add_argument("--output",type=Path);p.add_argument("--max-mib",type=int,default=32);p.add_argument("--license-reviewed",action="store_true");a=p.parse_args()
    if not 1<=a.max_mib<=128:p.error("limit must be 1–128 MiB")
    m=manifest(a.record)
    if a.file:
        if not a.output or not a.license_reviewed:p.error("file download requires output and license review acknowledgement")
        m=acquire(m,a.file,a.output,a.max_mib*1024*1024)
    print(json.dumps(m,indent=2))
if __name__=="__main__":main()
