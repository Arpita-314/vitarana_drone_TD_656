import unittest
from globalbench import run
from unittest.mock import patch
from acquire import manifest,acquire
import json,tempfile,hashlib
from pathlib import Path
H=b"country,modality,dataset_id,pair_id,site,session,measurement,reference,measurement_sigma,reference_sigma,unit\n"
P={"geo":{"unit":"m","tolerance":2}}
class GlobalTests(unittest.TestCase):
    def test_grouping(self):
        r=run(H+b"DE,geo,d,a,s,t,2,1,.1,.1,m\nGB,geo,e,b,s,t,3,1,.1,.1,m\n",P)
        self.assertEqual(r["countries"],["DE","GB"]);self.assertEqual(len(r["groups"]),2)
    def test_units(self):
        with self.assertRaises(ValueError):run(H+b"DE,geo,d,a,s,t,2,1,.1,.1,cm\n",P)
    def test_no_data(self):
        with self.assertRaises(ValueError):run(H,P)
    def test_manifest(self):
        with patch("acquire.fetch",return_value=json.dumps({"id":123,"metadata":{"title":"fixture"},"files":[]}).encode()):
            self.assertEqual(manifest("123")["record"],"123")
    def test_checksum(self):
        data=b"fixture";m={"record":"123","files":[{"key":"a","size":len(data),"checksum":"md5:"+hashlib.md5(data).hexdigest(),"url":"https://zenodo.org/api/files/a"}]}
        with tempfile.TemporaryDirectory() as d,patch("acquire.fetch",return_value=data):
            p=Path(d)/"a";self.assertEqual(acquire(m,"a",p,100)["sha256"],hashlib.sha256(data).hexdigest())
            self.assertEqual(p.read_bytes(),data)
