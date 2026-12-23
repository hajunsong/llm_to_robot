import functools, http.server, sys, time
class H(http.server.SimpleHTTPRequestHandler):
    def do_GET(self):
        if self.path == "/time":
            b = repr(time.time()).encode()
            self.send_response(200); self.send_header("Content-Length", str(len(b))); self.end_headers(); self.wfile.write(b)
        else:
            super().do_GET()
http.server.ThreadingHTTPServer((sys.argv[1], 8765), functools.partial(H, directory=sys.argv[2])).serve_forever()
