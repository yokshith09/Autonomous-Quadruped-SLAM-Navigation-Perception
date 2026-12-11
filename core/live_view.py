"""Live map and camera view in a web browser while the robot runs (stdlib HTTP server, one thread, read-only).

ros2_main.py starts it; open http://<robot-ip>:8080 on any computer on the same network. No ROS needed on that computer.
"""
import json
import threading
from http.server import BaseHTTPRequestHandler, HTTPServer
from socketserver import ThreadingMixIn

import numpy as np

PAGE = b"""<!doctype html><html><head><meta charset="utf-8"><title>LIMO live</title>
<style>body{background:#222;color:#eee;font:14px monospace;margin:8px}img{max-width:49vw;max-height:85vh;
vertical-align:top;margin-right:4px}</style></head><body><div id="s">connecting...</div>
<img id="m" alt="map"><img id="c" alt="no camera image (is the camera launched?)">
<script>
function tick(){var t=Date.now();
 document.getElementById('m').src='/map.png?'+t; document.getElementById('c').src='/camera.jpg?'+t;
 fetch('/status.json?'+t).then(r=>r.json()).then(j=>{document.getElementById('s').textContent=
  Object.keys(j).map(k=>k+': '+j[k]).join('   ')}).catch(e=>{document.getElementById('s').textContent='robot program not running'});}
setInterval(tick,1000); tick();
</script></body></html>"""


def image_to_bgr(msg):
    """sensor_msgs/Image -> HxWx3 uint8 BGR, without cv_bridge. None for encodings not handled."""
    h, w, step, enc = msg.height, msg.width, msg.step, msg.encoding
    buf = np.frombuffer(bytes(msg.data), np.uint8)
    if enc in ("rgb8", "bgr8"):
        img = buf.reshape(h, step)[:, :w * 3].reshape(h, w, 3)
        return img[:, :, ::-1].copy() if enc == "rgb8" else img
    if enc == "mono8":
        img = buf.reshape(h, step)[:, :w]
        return np.dstack([img] * 3)
    if enc in ("16UC1", "mono16"):   # depth in mm: 0-4 m shown as grey levels
        d = buf.view(np.uint16).reshape(h, step // 2)[:, :w].astype(np.float32)
        img = (np.clip(d / 4000.0, 0, 1) * 255).astype(np.uint8)
        return np.dstack([img] * 3)
    return None


class _Server(ThreadingMixIn, HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def start(port, get_map_bgr, get_camera_msg, get_status):
    """Serve the page in a daemon thread. Callbacks run in the server thread and must only read state."""
    import cv2

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):   # keep the robot terminal readable
            pass

        def _send(self, code, ctype, body):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = self.path.split("?")[0]
            try:
                if path == "/":
                    return self._send(200, "text/html", PAGE)
                if path == "/status.json":
                    return self._send(200, "application/json", json.dumps(get_status()).encode())
                if path == "/map.png":
                    ok, buf = cv2.imencode(".png", get_map_bgr())
                    return self._send(200, "image/png", buf.tobytes())
                if path == "/camera.jpg":
                    msg = get_camera_msg()
                    img = image_to_bgr(msg) if msg is not None else None
                    if img is None:
                        return self._send(404, "text/plain", b"no camera image")
                    ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 70])
                    return self._send(200, "image/jpeg", buf.tobytes())
                self._send(404, "text/plain", b"not found")
            except Exception as e:   # a failed frame must never stop the robot program
                try:
                    self._send(503, "text/plain", str(e).encode())
                except Exception:
                    pass

    srv = _Server(("0.0.0.0", port), Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv
