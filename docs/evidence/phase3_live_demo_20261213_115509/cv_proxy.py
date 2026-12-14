from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.request import Request, urlopen

TOKEN = "change-me-local-token"

class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path != "/video":
            self.send_error(404)
            return

        req = Request(
            "http://127.0.0.1:8765/video/annotated",
            headers={"Authorization": "Bearer " + TOKEN}
        )

        try:
            upstream = urlopen(req, timeout=10)
            self.send_response(200)
            self.send_header(
                "Content-Type",
                upstream.headers.get(
                    "Content-Type",
                    "multipart/x-mixed-replace; boundary=frame"
                )
            )
            self.send_header("Cache-Control", "no-store")
            self.end_headers()

            print("Authenticated MJPEG stream connected.")

            while True:
                chunk = upstream.read(8192)
                if not chunk:
                    break
                self.wfile.write(chunk)
                self.wfile.flush()

        except (BrokenPipeError, ConnectionResetError):
            print("Browser disconnected.")
        except Exception as e:
            print("Proxy error:", e)

    def log_message(self, format, *args):
        print(format % args)

server = ThreadingHTTPServer(("127.0.0.1", 8766), Handler)
print("SS Drone OS local CV proxy: http://127.0.0.1:8766/video")
server.serve_forever()
