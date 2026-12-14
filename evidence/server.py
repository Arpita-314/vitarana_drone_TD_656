"""Local-only HTTP evidence API and browser interface."""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import json
from audit import audit
from urllib.parse import urlsplit, parse_qs

class Handler(BaseHTTPRequestHandler):
    def reply(self,status,body,kind="application/json"):
        self.send_response(status)
        self.send_header("Content-Type",kind)
        self.send_header("Content-Length",str(len(body)))
        self.send_header("Cache-Control","no-store")
        self.send_header("X-Content-Type-Options","nosniff")
        self.send_header("Content-Security-Policy","default-src 'none'; script-src 'self'; style-src 'self'; connect-src 'self'; base-uri 'none'; frame-ancestors 'none'")
        self.end_headers(); self.wfile.write(body)
    def js(self,status,obj):
        self.reply(status,json.dumps(obj,allow_nan=False).encode())
    def do_GET(self):
        path=urlsplit(self.path).path
        if path=="/health": self.js(200,{"status":"ok"})
        elif path in ("/","/app.js","/style.css"):
            name,kind={"/":("index.html","text/html"),"/app.js":("app.js","text/javascript"),"/style.css":("style.css","text/css")}[path]
            self.reply(200,(Path(__file__).parent/"web"/name).read_bytes(),kind+"; charset=utf-8")
        else: self.js(404,{"error":"not found"})
    def do_POST(self):
        try:
            url=urlsplit(self.path)
            if url.path!="/verify": self.js(404,{"error":"not found"}); return
            if self.headers.get("Origin") not in (None,"http://127.0.0.1:8765"):
                self.js(403,{"error":"origin not allowed"}); return
            n=int(self.headers.get("Content-Length","-1"))
            if not 0<=n<=5_000_000: self.js(413,{"error":"invalid input size"}); return
            if self.headers.get_content_type()!="text/csv": self.js(415,{"error":"expected text/csv"}); return
            q=parse_qs(url.query)
            self.connection.settimeout(10)
            data=self.rfile.read(n)
            if len(data)!=n: raise ValueError("truncated request")
            self.js(200,audit(data,float(q["tolerance"][0]),float(q.get("coverage",[".95"])[0])))
        except (ValueError, KeyError, UnicodeError, OSError):
            self.js(400,{"error":"invalid input or policy"})
if __name__=="__main__":
    print("Vitarana: http://127.0.0.1:8765")
    ThreadingHTTPServer(("127.0.0.1",8765),Handler).serve_forever()
