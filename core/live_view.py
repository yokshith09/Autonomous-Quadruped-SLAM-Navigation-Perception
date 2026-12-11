"""Live map and camera view in a web browser while the robot runs (stdlib HTTP server, one thread, read-only).

ros2_main.py starts it; open http://<robot-ip>:8080 on any computer on the same network. No ROS needed on that computer.
"""
import json
import math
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


ROBOT_L, ROBOT_W = 0.322, 0.220   # LIMO Pro body, m


def render_map(grid, cam_occ, pose, trail, path, start=(0.0, 0.0), scale=4, info_lines=()):
    """Map for people (BGR): what each colour means is printed under it. Cropped to the seen area, +y up.
    grey = unknown, white = free (seen by the lidar), red = obstacle seen by the lidar, orange = obstacle seen only by
    the depth camera, pale green = floor within 0.5 m of the driven path (visited), green line = path driven,
    yellow = current plan, cyan = frontier (free cell next to unknown: still to explore), blue square = start."""
    import cv2
    lo = grid.grid_log_odds
    free, occ = lo <= grid.thresh_free, lo >= grid.thresh_occ
    img = np.full(lo.shape + (3,), 60, np.uint8)
    img[free] = (230, 230, 230)
    def to_px(x, y):
        return int((x - grid.x_min) / grid.res), int((y - grid.y_min) / grid.res)
    if len(trail) > 1:
        tr = np.zeros(lo.shape, np.uint8)
        cv2.polylines(tr, [np.array([to_px(x, y) for x, y in trail], np.int32)], False, 1, 1)
        visited = cv2.dilate(tr, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (21, 21))) > 0
        img[visited & free] = (200, 235, 200)
    unknown = ~free & ~occ
    frontier = free & (cv2.dilate(unknown.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0)
    img[frontier] = (230, 200, 0)
    img[occ] = (40, 40, 220)
    if cam_occ is not None:
        img[cam_occ] = (0, 140, 255)
    known = free | occ
    ys, xs = np.nonzero(known)
    if len(xs):
        m = int(1.0 / grid.res)
        x0, x1 = max(0, xs.min() - m), min(lo.shape[1], xs.max() + m + 1)
        y0, y1 = max(0, ys.min() - m), min(lo.shape[0], ys.max() + m + 1)
    else:
        x0, y0, x1, y1 = 0, 0, lo.shape[1], lo.shape[0]
    img = cv2.resize(img[y0:y1, x0:x1], None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)
    def P(x, y):
        px, py = to_px(x, y)
        return int((px - x0 + 0.5) * scale), int((py - y0 + 0.5) * scale)
    if path:
        cv2.polylines(img, [np.array([P(*p) for p in path], np.int32)], False, (0, 220, 255), 2)
    if len(trail) > 1:
        cv2.polylines(img, [np.array([P(x, y) for x, y in trail], np.int32)], False, (0, 160, 0), 2)
    sx, sy = P(*start)
    cv2.rectangle(img, (sx - 6, sy - 6), (sx + 6, sy + 6), (200, 80, 0), 2)
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    corners = [(x + c * a - s * b, y + s * a + c * b) for a, b in
               ((ROBOT_L / 2, ROBOT_W / 2), (ROBOT_L / 2, -ROBOT_W / 2), (-ROBOT_L / 2, -ROBOT_W / 2),
                (-ROBOT_L / 2, ROBOT_W / 2))]
    cv2.polylines(img, [np.array([P(*q) for q in corners], np.int32)], True, (200, 0, 200), 2)
    cv2.line(img, P(x, y), P(x + 0.3 * c, y + 0.3 * s), (200, 0, 200), 2)
    img = cv2.flip(img, 0)   # +y up
    bar = int(1.0 / grid.res * scale)   # 1 m scale bar
    h = img.shape[0]
    cv2.line(img, (10, h - 12), (10 + bar, h - 12), (0, 0, 0), 3)
    cv2.putText(img, "1 m", (14 + bar, h - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 1)
    legend = ["grey unknown | white free | red obstacle (lidar) | orange obstacle (depth camera) | cyan frontier",
              "pale green visited (0.5 m around path) | green path driven | yellow plan | blue start | magenta robot"]
    lines = legend + list(info_lines)
    pad = np.full((18 * len(lines) + 8, max(img.shape[1], 720), 3), 255, np.uint8)
    for i, t in enumerate(lines):
        cv2.putText(pad, t, (6, 18 * (i + 1)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 1)
    if img.shape[1] < pad.shape[1]:
        img = cv2.copyMakeBorder(img, 0, 0, 0, pad.shape[1] - img.shape[1], cv2.BORDER_CONSTANT, value=(255, 255, 255))
    return np.vstack([img, pad])


def visited_area_m2(grid, trail, radius_m=0.5):
    """Free floor within radius_m of the driven path (the floor the robot has been next to), m2."""
    import cv2
    if len(trail) < 2:
        return 0.0
    tr = np.zeros(grid.grid_log_odds.shape, np.uint8)
    pts = np.array([((x - grid.x_min) / grid.res, (y - grid.y_min) / grid.res) for x, y in trail], np.int32)
    cv2.polylines(tr, [pts], False, 1, 1)
    k = 2 * int(round(radius_m / grid.res)) + 1
    v = cv2.dilate(tr, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))) > 0
    return float(np.count_nonzero(v & (grid.grid_log_odds <= grid.thresh_free))) * grid.res ** 2
