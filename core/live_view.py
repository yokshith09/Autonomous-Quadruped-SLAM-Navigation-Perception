"""Live map and camera view in a web browser while the robot runs (stdlib HTTP server, one thread, read-only).

ros2_main.py starts it; open http://<robot-ip>:8080 on any computer on the same network. No ROS needed on that computer.
"""
import json
import math
import threading
from http.server import BaseHTTPRequestHandler, HTTPServer
from socketserver import ThreadingMixIn

import numpy as np

PAGE = b"""<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width"><title>LIMO live</title>
<style>html,body{height:100%;margin:0}body{background:#f4f4f4;color:#222;font:14px sans-serif;display:flex;flex-direction:column}
#s{padding:4px 8px;flex:none}#s b{margin-right:14px;font-weight:normal}#s b:first-child{font-weight:bold}
#w{flex:1;min-height:0;display:flex;gap:6px;padding:0 6px 6px}
#w figure{margin:0;min-width:0;min-height:0;display:flex;flex-direction:column}#mf{flex:3}#cf{flex:2}
#w img{flex:1;min-height:0;width:100%;object-fit:contain;background:#fff}
figcaption{font-size:12px;color:#555;padding:2px 0}
@media (max-aspect-ratio:1/1){#w{flex-direction:column}}</style></head><body><div id="s">connecting...</div>
<div id="w"><figure id="mf"><figcaption>map</figcaption><img id="m" alt="map"></figure>
<figure id="cf"><figcaption>camera</figcaption><img id="c" alt="no camera image (is the camera launched?)"></figure></div>
<script>
function g(i){return document.getElementById(i)}
// The next picture is asked for only after the last one has arrived: a slow Wi-Fi then shows fewer pictures, not old ones.
function load(i,u,ms){var e=g(i),n=function(){setTimeout(function(){e.src=u+'?'+Date.now()},ms)};e.onload=n;e.onerror=n;e.src=u}
load('m','/map.png',1000);load('c','/camera.jpg',500);
// A page left open from an earlier run reloads itself when a new run starts (an old layout stays otherwise).
var run=null;
setInterval(function(){fetch('/status.json?'+Date.now()).then(r=>r.json()).then(j=>{if(run===null)run=j.run;else if(j.run!==run)location.reload();g('s').innerHTML='';
 Object.keys(j).forEach(k=>{var b=document.createElement('b');b.textContent=k+': '+j[k];g('s').appendChild(b)})})
 .catch(e=>{g('s').textContent='robot program not running'})},1000);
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
    # Requests are waited for at server_close(): a request thread killed at exit while OpenCV encodes a picture aborted
    # the program after its results were saved (robot run limo_20261222_151556: "terminate called without an active
    # exception", core dumped).
    daemon_threads = False
    block_on_close = True
    allow_reuse_address = True


def stop(srv):
    """Stop serving and wait for the requests in progress (each takes a few ms)."""
    if srv is not None:
        srv.shutdown()
        srv.server_close()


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


def layout(grid, cam_occ=None):
    """-> (floor, solid): the room layout for people. One kind of obstacle, whichever sensor saw it: camera marks beside a
    wall or leg that the lidar has as well are the same object and are not drawn twice. Specks are left out."""
    import cv2
    lo = grid.grid_log_odds
    occ, free = lo >= grid.thresh_occ, lo <= grid.thresh_free
    k3 = np.ones((3, 3), np.uint8)
    if cam_occ is not None:
        lidar = occ & ~cam_occ
        occ = lidar | (cam_occ & (cv2.dilate(lidar.astype(np.uint8), k3) == 0))
    free = cv2.morphologyEx(free.astype(np.uint8), cv2.MORPH_CLOSE, k3) > 0           # single unseen cells in seen floor
    _, lab, st, _ = cv2.connectedComponentsWithStats((free & ~occ).astype(np.uint8), connectivity=4)
    big = st[:, cv2.CC_STAT_AREA] * grid.res ** 2 > 0.3                               # slivers seen past a wall
    big[0] = False
    floor = big[lab]
    solid = occ & (cv2.dilate(floor.astype(np.uint8), k3) > 0)                       # only what borders on that floor
    return floor & ~solid, solid


def render_map(grid, cam_occ, pose, trail, path, start=(0.0, 0.0), scale=4, info_lines=(), covered=None, target=None):
    """Floor plan for people (BGR), cropped to the seen area, +y up. Grey: not seen. White: floor. Black: walls and
    obstacles. Green: floor already explored. Blue line: driven. Orange: plan and target. S: start."""
    import cv2
    floor, solid = layout(grid, cam_occ)
    img = np.full(floor.shape + (3,), 190, np.uint8)
    img[floor] = (255, 255, 255)
    if covered is not None:
        img[(covered > 0) & floor] = (190, 235, 190)
    img[solid] = (30, 30, 30)

    def to_px(x, y):
        return (x - grid.x_min) / grid.res, (y - grid.y_min) / grid.res
    ys, xs = np.nonzero(floor | solid)
    m = int(0.5 / grid.res)
    x0, x1 = (max(0, xs.min() - m), min(floor.shape[1], xs.max() + m + 1)) if len(xs) else (0, floor.shape[1])
    y0, y1 = (max(0, ys.min() - m), min(floor.shape[0], ys.max() + m + 1)) if len(xs) else (0, floor.shape[0])
    img = cv2.resize(img[y0:y1, x0:x1], None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)

    def P(x, y):
        px, py = to_px(x, y)
        return int((px - x0) * scale), int((py - y0) * scale)
    line = lambda pts, col, w: cv2.polylines(img, [np.array([P(*q) for q in pts], np.int32)], False, col, w, cv2.LINE_AA)
    if len(trail) > 1:
        line([(x, y) for x, y in trail], (200, 110, 30), 2)
    if path:
        line(path, (0, 140, 255), 2)
    if target is not None:
        cv2.circle(img, P(*target), 7, (0, 140, 255), 2, cv2.LINE_AA)
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    B = lambda a, b: P(x + c * a - s * b, y + s * a + c * b)
    L, W = ROBOT_L / 2, ROBOT_W / 2
    cv2.fillPoly(img, [np.array([B(L, W), B(L, -W), B(-L, -W), B(-L, W)], np.int32)], (60, 60, 220), cv2.LINE_AA)
    cv2.fillPoly(img, [np.array([B(L + 0.12, 0), B(L, W), B(L, -W)], np.int32)], (60, 60, 220), cv2.LINE_AA)   # nose
    img = cv2.flip(img, 0)   # +y up
    h = img.shape[0]
    sx, sy = P(*start)
    cv2.putText(img, "S", (sx - 6, h - sy + 6), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (160, 0, 160), 2, cv2.LINE_AA)
    bar = int(1.0 / grid.res * scale)   # 1 m scale bar
    pad = np.full((52 + 18 * len(info_lines), max(img.shape[1], 640), 3), 255, np.uint8)
    text = lambda t, x_, y_: cv2.putText(pad, t, (x_, y_), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 1, cv2.LINE_AA)
    x_ = 8
    for col, name in (((30, 30, 30), "wall / obstacle"), ((190, 235, 190), "explored"), ((255, 255, 255), "seen, not explored"),
                      ((190, 190, 190), "not seen"), ((200, 110, 30), "driven"), ((0, 140, 255), "plan")):
        cv2.rectangle(pad, (x_, 6), (x_ + 14, 20), col, -1)
        cv2.rectangle(pad, (x_, 6), (x_ + 14, 20), (90, 90, 90), 1)
        text(name, x_ + 19, 18)
        x_ += 27 + int(7.6 * len(name))
    cv2.line(pad, (8, 38), (8 + bar, 38), (0, 0, 0), 3)
    text("1 m      red: robot    S: start", 14 + bar, 42)
    for i, t in enumerate(info_lines):
        text(t, 8, 60 + 18 * i)
    if img.shape[1] < pad.shape[1]:
        img = cv2.copyMakeBorder(img, 0, 0, 0, pad.shape[1] - img.shape[1], cv2.BORDER_CONSTANT, value=(190, 190, 190))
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
