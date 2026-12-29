import http.server
import os
import threading
import webbrowser

PORT = 8765
PAGE = "litterbotsim"

os.chdir(os.path.dirname(os.path.abspath(__file__)))


class Handler(http.server.SimpleHTTPRequestHandler):
    extensions_map = {**http.server.SimpleHTTPRequestHandler.extensions_map,
                      ".js": "text/javascript", ".json": "application/json", ".wasm": "application/wasm"}

    def log_message(self, *args):
        pass


server = http.server.ThreadingHTTPServer(("127.0.0.1", PORT), Handler)
address = f"http://localhost:{PORT}/{PAGE}/"
print(f"The simulator is running at {address}\nClose this window to stop it.")
if not os.environ.get("NO_BROWSER"):
    threading.Timer(1, webbrowser.open, [address]).start()
server.serve_forever()
