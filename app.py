from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path


class WebGameHandler(SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        web_root = Path(__file__).resolve().parent / 'web'
        super().__init__(*args, directory=str(web_root), **kwargs)


if __name__ == '__main__':
    server = ThreadingHTTPServer(('0.0.0.0', 8000), WebGameHandler)
    print('Flight Sim Web running at http://127.0.0.1:8000')
    server.serve_forever()
