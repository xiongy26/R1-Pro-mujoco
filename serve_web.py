#!/usr/bin/env python3
"""本地 MuJoCo WASM 仿真入口：python3 serve_web.py [--port 8080]。"""
import argparse
from functools import partial
from http.server import ThreadingHTTPServer,SimpleHTTPRequestHandler
from pathlib import Path
from urllib.parse import unquote, urlsplit
class Handler(SimpleHTTPRequestHandler):
    extensions_map={**SimpleHTTPRequestHandler.extensions_map,'.wasm':'application/wasm','.js':'text/javascript'}
    def do_GET(self):
        if self.path=='/':
            self.send_response(302);self.send_header('Location','/web/');self.end_headers();return
        path=unquote(urlsplit(self.path).path)
        if not path.startswith(('/web/','/assets/')) or any(part.startswith('.') for part in path.split('/') if part):
            self.send_error(404);return
        super().do_GET()
    def do_HEAD(self):
        path=unquote(urlsplit(self.path).path)
        if not path.startswith(('/web/','/assets/')) or any(part.startswith('.') for part in path.split('/') if part):
            self.send_error(404);return
        super().do_HEAD()
def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--port',type=int,default=8080);p.add_argument('--host',default='127.0.0.1');a=p.parse_args()
    with ThreadingHTTPServer((a.host,a.port),partial(Handler,directory=str(Path(__file__).resolve().parent))) as server:
        print(f'R1 Pro 居家仿真: http://{a.host}:{a.port}/web/',flush=True)
        try:server.serve_forever()
        except KeyboardInterrupt:pass
if __name__=='__main__':main()
