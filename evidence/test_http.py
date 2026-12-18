import unittest, threading, urllib.request, json
from http.server import ThreadingHTTPServer
from server import Handler
from pathlib import Path
class HTTPTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.server=ThreadingHTTPServer(("127.0.0.1",0),Handler)
        cls.thread=threading.Thread(target=cls.server.serve_forever,daemon=True);cls.thread.start()
        cls.base="http://127.0.0.1:"+str(cls.server.server_port)
    @classmethod
    def tearDownClass(cls):
        cls.server.shutdown();cls.server.server_close();cls.thread.join()
    def test_health(self):
        with urllib.request.urlopen(self.base+"/health",timeout=5) as r:
            self.assertEqual(json.load(r)["status"],"ok")
    def test_ui_assets(self):
        for path in ("/","/app.js","/style.css"):
            with urllib.request.urlopen(self.base+path,timeout=5) as r:
                self.assertEqual(r.status,200);self.assertTrue(r.read())
    def test_verify(self):
        data=Path(__file__).with_name("sample.csv").read_bytes()
        req=urllib.request.Request(self.base+"/verify?tolerance=2",data=data,headers={"Content-Type":"text/csv"})
        with urllib.request.urlopen(req,timeout=5) as r:
            self.assertEqual(json.load(r)["counts"],{"pass":1,"fail":1,"inconclusive":1})
