#!/usr/bin/env python3
# ============================================================================
#  soft_xinu.py  —  Robot-Arm AIPL bridge / "soft Xinu" runtime
# ----------------------------------------------------------------------------
#  Serves the 3D robot-arm simulator (index.html) and exposes the SAME
#  HTTP actor protocol that a real Xinu node speaks:
#
#      POST /actor/load            body = AIPL (.abcl) source  -> boots a world
#      GET  /actor/send?to=NAME&m=METHOD&arg=N   -> synchronous call, returns reply
#
#  In the default "soft" mode the AIPL program runs *in-process* on the
#  bundled Py-I interpreter (the actors stay resident between requests, exactly
#  like a Xinu node keeps its actors alive).  Point --xinu HOST:PORT at a real
#  Pi running Xinu+AIPL and the very same browser drives the real hardware:
#  /actor/load is compiled with aipl2c --xinu-jit and POSTed, /actor/send is
#  proxied verbatim.
#
#  Convenience endpoints used by the simulator front-end:
#      GET /api/envs               -> list of built-in AIPL environments
#      GET /api/src?env=ID         -> source of one environment
#      POST/GET /api/load?env=ID   -> load a built-in env (or POST raw body)
#      GET /api/step               -> ctrl.tick() then read all 6 joints + grip
#      GET /api/reset              -> ctrl.reset()
#
#  Usage:
#      python3 soft_xinu.py                 # soft mode, http://127.0.0.1:8020/
#      python3 soft_xinu.py --port 8020
#      python3 soft_xinu.py --xinu 192.168.3.52:80   # drive a real Xinu node
# ============================================================================

import argparse
import json
import os
import sys
import threading
import urllib.request
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
ARM_DIR = os.path.join(HERE, "arm")
REPO = "/Users/kodamay/ocaml-app/abclcp-project"
PYI = os.path.join(REPO, "src", "python-aipl")
AIPL2C = os.path.join(REPO, "src", "aipl2c.ml")   # compiled binary resolved lazily

# Ordered list of built-in environments (id -> human title).
ENVS = [
    ("home_wave",   "ホーミング & ウェーブ"),
    ("pick_place",  "ピック & プレース (A→B搬送)"),
    ("stacking",    "積み上げ (タワー)"),
    ("palletize",   "パレタイズ (3×3格子)"),
    ("sort_color",  "色仕分け (2ビン分別)"),
    ("draw_circle", "円を描く (軌跡)"),
    ("weld_seam",   "溶接シーム倣い (往復)"),
]

# The fixed actor contract every environment program obeys.
JOINTS = ["j0", "j1", "j2", "j3", "j4", "j5"]   # 6 articulated joints
GRIP = "grip"

# ----------------------------------------------------------------------------
#  Py-I embedding ("soft Xinu")
# ----------------------------------------------------------------------------
sys.path.insert(0, PYI)
from aipl_parser import parse as parse_src           # noqa: E402
from aipl_interp import Interpreter, Frame            # noqa: E402
from aipl_runtime import Future                       # noqa: E402
from aipl_ast import GlobalStmt                       # noqa: E402


class SoftWorld:
    """A resident Py-I interpreter holding the spawned arm actors."""

    def __init__(self, src):
        self.interp = None
        self._boot(src)

    def _boot(self, src):
        prog = parse_src(src)
        interp = Interpreter(prog)
        frame = Frame(actor=None, sender=None)
        # AI-actor preamble (harmless; keeps globals reachable)
        for stmt in getattr(interp, "_preamble_globals", []):
            try:
                interp.exec_stmt(stmt, frame)
            except Exception as e:
                print("[soft] preamble:", e, file=sys.stderr)
        # Top-level: spawns motors + controller, sends bind()
        for d in interp.program.decls:
            if isinstance(d, GlobalStmt):
                interp.exec_stmt(d.stmt, frame)
        self.interp = interp

    def call(self, name, method, args, timeout=3.0):
        actor = self.interp.scheduler.get(name)
        if actor is None:
            raise KeyError("no actor named %r" % name)
        # Trim args to the method's declared arity so a Xinu-style
        # `...&arg=0` poke of a 0-param method (get/tick/reset) doesn't
        # trip an arity error.
        args = list(args)
        try:
            for m in actor.cls.methods:
                if m.name == method:
                    args = args[:len(m.params or [])]
                    break
        except Exception:
            pass
        fut = Future()
        actor.send_method(method, args, sender=None, reply_future=fut)
        return fut.get(timeout=timeout)

    def read_angle(self, name):
        """Read a Motor's commanded angle via its mailbox get() so the
        read is ordered AFTER any goto() the controller just sent (FIFO
        per actor) — avoids reading a stale field before goto applies."""
        return self.call(name, "get", [])

    def shutdown(self):
        try:
            self.interp.scheduler.shutdown()
        except Exception:
            pass


# ----------------------------------------------------------------------------
#  Real-Xinu proxy mode
# ----------------------------------------------------------------------------
class XinuWorld:
    """Talks the actor protocol to a real Xinu node over HTTP."""

    def __init__(self, host):
        self.host = host  # "ip:port"

    def _http(self, path, body=None, timeout=20):
        url = "http://%s%s" % (self.host, path)
        data = body.encode() if isinstance(body, str) else body
        req = urllib.request.Request(
            url, data=data, method=("POST" if data else "GET"))
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return r.read().decode("ascii", "replace")

    def load(self, src):
        # Compile AIPL -> C (xinu-jit) then POST to the node's /actor/load.
        import subprocess, tempfile
        binx = os.path.join(REPO, "_build", "default", "src", "aipl2c.exe")
        with tempfile.NamedTemporaryFile("w", suffix=".abcl", delete=False) as f:
            f.write(src)
            abcl = f.name
        cfile = abcl[:-5] + ".c"
        subprocess.run([binx, abcl, "--xinu-jit", "-o", cfile], check=True)
        return self._http("/actor/load", body=open(cfile).read())

    def call(self, name, method, args, timeout=6.0):
        a = args[0] if args else 0
        path = "/actor/send?to=%s&m=%s&arg=%s" % (
            urllib.parse.quote(str(name)), urllib.parse.quote(method),
            urllib.parse.quote(str(a)))
        out = self._http(path, timeout=timeout)
        try:
            return float(out.strip().split()[0])
        except Exception:
            return out.strip()

    def read_angle(self, name):
        return self.call(name, "get", [])

    def shutdown(self):
        pass


# ----------------------------------------------------------------------------
#  Server state
# ----------------------------------------------------------------------------
class Bridge:
    def __init__(self, xinu_host=None):
        self.xinu_host = xinu_host
        self.world = None
        self.lock = threading.Lock()
        # ---- rover screen: 4 wheel Xinu nodes + 1 arm node ----
        self.rover = None            # dict: {"wheel0..3":SoftWorld, "arm":SoftWorld}
        self.rlock = threading.Lock()

    def load_src(self, src):
        with self.lock:
            if self.world is not None:
                self.world.shutdown()
                self.world = None
            if self.xinu_host:
                self.world = XinuWorld(self.xinu_host)
                return self.world.load(src)
            else:
                self.world = SoftWorld(src)
                return "ok\n"

    def step(self):
        with self.lock:
            if self.world is None:
                return None
            t = self.world.call("ctrl", "tick", [])
            joints = [float(self.world.read_angle(j)) for j in JOINTS]
            grip = float(self.world.read_angle(GRIP))
            return {"t": t, "j": joints, "grip": grip}

    def reset(self):
        with self.lock:
            if self.world is None:
                return None
            return self.world.call("ctrl", "reset", [])

    def send(self, to, method, arg):
        with self.lock:
            if self.world is None:
                return ""
            args = []
            if arg is not None and arg != "":
                args = [float(arg) if ("." in str(arg)) else int(arg)]
            return self.world.call(to, method, args)

    # ---------------- rover screen (multi-node) ----------------
    # Nodes: wheel0..3 (4 Xinu, one per wheel) + cam (vision Xinu) +
    #        j0..j5,grip (7 Xinu, one per arm joint, each programmable).
    ROVER_JOINTS = ("j0", "j1", "j2", "j3", "j4", "j5")

    def rover_load(self):
        def src(n):
            return open(os.path.join(ARM_DIR, n)).read()
        wheel_src = src("rover_wheel.abcl")
        cam_src = src("rover_cam.abcl")
        with self.rlock:
            if self.rover is not None:
                for w in self.rover.values():
                    w.shutdown()
            if self.xinu_host:
                raise RuntimeError("rover screen requires soft mode")
            nodes = {}
            for i in range(4):
                nodes["wheel%d" % i] = SoftWorld(wheel_src)   # 1 Xinu / wheel
            nodes["cam"] = SoftWorld(cam_src)                  # vision Xinu
            for j in self.ROVER_JOINTS:
                nodes[j] = SoftWorld(src("rover_%s.abcl" % j)) # 1 Xinu / joint
            nodes["grip"] = SoftWorld(src("rover_grip.abcl"))
            self.rover = nodes
        return "ok\n"

    def rover_drive(self, grid, cols, rows, speed, phase, steer_sign=1.0, nav=1):
        """One vision-driven control step. The wrist-cam histogram `grid`
        is processed by the cam Xinu -> steer; the 4 wheel Xinu apply the
        camera's steer (differential drive); the 7 joint Xinu each map the
        commanded `phase` to their own angle. Returns the whole state.
        nav=0 (during a pick) drives straight (ignore camera steer)."""
        with self.rlock:
            if self.rover is None:
                return None
            cam = self.rover["cam"]
            ready = cam.call("cam", "update", [list(grid), int(cols), int(rows)])
            steer = float(cam.call("cam", "get_steer", []))
            strength = float(cam.call("cam", "get_strength", []))
            eff = (steer_sign * steer) if nav else 0.0
            wheels = []
            for i in range(4):
                left = (i == 0 or i == 2)
                tv = speed * (1.0 - eff) if left else speed * (1.0 + eff)
                nd = self.rover["wheel%d" % i]
                nd.call("w", "set_v", [float(tv)])
                v = float(nd.call("w", "tick", []))
                spin = float(nd.call("w", "get_spin", []))
                wheels.append({"v": v, "spin": spin})
            joints = []
            for name in self.ROVER_JOINTS:
                nd = self.rover[name]
                nd.call("jt", "set_phase", [int(phase)])
                joints.append(float(nd.call("jt", "tick", [])))
            g = self.rover["grip"]
            g.call("jt", "set_phase", [int(phase)])
            grip = float(g.call("jt", "tick", []))
            return {"steer": steer, "ready": int(ready) if ready is not None else 0,
                    "strength": strength, "wheels": wheels,
                    "joints": joints, "grip": grip}

    def rover_reset(self):
        return self.rover_load()


BRIDGE = None


# ----------------------------------------------------------------------------
#  HTTP handler
# ----------------------------------------------------------------------------
class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *a):
        pass  # quiet

    def _send(self, code, body, ctype="text/plain; charset=utf-8"):
        if isinstance(body, str):
            body = body.encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        try:
            self.wfile.write(body)
        except Exception:
            pass

    def _json(self, obj, code=200):
        self._send(code, json.dumps(obj), "application/json; charset=utf-8")

    # ---- GET ----
    def do_GET(self):
        u = urllib.parse.urlparse(self.path)
        q = urllib.parse.parse_qs(u.query)
        path = u.path

        if path in ("/", "/index.html", "/rover.html"):
            fname = "rover.html" if path == "/rover.html" else "index.html"
            try:
                with open(os.path.join(HERE, fname), "rb") as f:
                    self._send(200, f.read(), "text/html; charset=utf-8")
            except FileNotFoundError:
                self._send(404, fname + " not found\n")
            return

        if path == "/api/rover/load":
            try:
                self._send(200, BRIDGE.rover_load())
            except Exception as e:
                self._send(500, "rover load error: %s\n" % e)
            return
        if path == "/api/rover/reset":
            try:
                BRIDGE.rover_reset(); self._send(200, "ok\n")
            except Exception as e:
                self._send(500, "rover reset error: %s\n" % e)
            return

        if path == "/api/envs":
            mode = "xinu:" + BRIDGE.xinu_host if BRIDGE.xinu_host else "soft"
            self._json({"mode": mode,
                        "envs": [{"id": i, "title": t} for (i, t) in ENVS]})
            return

        if path == "/api/src":
            env = (q.get("env") or [""])[0]
            fp = os.path.join(ARM_DIR, env + ".abcl")
            if not os.path.isfile(fp):
                self._send(404, "no such env\n"); return
            with open(fp) as f:
                self._send(200, f.read()); return

        if path == "/api/load":
            env = (q.get("env") or [""])[0]
            fp = os.path.join(ARM_DIR, env + ".abcl")
            if not os.path.isfile(fp):
                self._send(404, "no such env\n"); return
            try:
                out = BRIDGE.load_src(open(fp).read())
                self._send(200, out)
            except Exception as e:
                self._send(500, "load error: %s\n" % e)
            return

        if path == "/api/step":
            try:
                st = BRIDGE.step()
                if st is None:
                    self._send(409, "no world loaded\n"); return
                self._json(st)
            except Exception as e:
                self._send(500, "step error: %s\n" % e)
            return

        if path == "/api/reset":
            try:
                BRIDGE.reset(); self._send(200, "ok\n")
            except Exception as e:
                self._send(500, "reset error: %s\n" % e)
            return

        if path == "/actor/send":
            to = (q.get("to") or [""])[0]
            m = (q.get("m") or [""])[0]
            arg = (q.get("arg") or [None])[0]
            try:
                v = BRIDGE.send(to, m, arg)
                self._send(200, "%s\n" % v)
            except Exception as e:
                self._send(500, "send error: %s\n" % e)
            return

        self._send(404, "not found\n")

    # ---- POST ----
    def do_POST(self):
        u = urllib.parse.urlparse(self.path)
        path = u.path
        length = int(self.headers.get("Content-Length", 0))
        body = self.rfile.read(length).decode("utf-8") if length else ""

        if path in ("/actor/load", "/api/load"):
            try:
                out = BRIDGE.load_src(body)
                self._send(200, out)
            except Exception as e:
                self._send(500, "load error: %s\n" % e)
            return

        if path == "/api/rover/drive":
            try:
                d = json.loads(body) if body else {}
                rstate = BRIDGE.rover_drive(
                    d.get("grid", []), d.get("cols", 16), d.get("rows", 6),
                    float(d.get("speed", 0.0)), int(d.get("phase", 0)),
                    float(d.get("steer_sign", 1.0)), int(d.get("nav", 1)))
                if rstate is None:
                    self._send(409, "no rover loaded\n"); return
                self._json(rstate)
            except Exception as e:
                self._send(500, "rover drive error: %s\n" % e)
            return

        self._send(404, "not found\n")

    def do_OPTIONS(self):
        self.send_response(204)
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET,POST,OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "*")
        self.send_header("Content-Length", "0")
        self.end_headers()


def main():
    global BRIDGE
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8020)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--xinu", default=None,
                    help="drive a real Xinu node, e.g. 192.168.3.52:80")
    ap.add_argument("--env", default="home_wave",
                    help="environment to auto-load at startup")
    args = ap.parse_args()

    BRIDGE = Bridge(xinu_host=args.xinu)

    # Auto-load the startup environment so the page works immediately.
    try:
        fp = os.path.join(ARM_DIR, args.env + ".abcl")
        if os.path.isfile(fp):
            BRIDGE.load_src(open(fp).read())
    except Exception as e:
        print("[soft] startup load failed:", e, file=sys.stderr)

    srv = ThreadingHTTPServer((args.host, args.port), Handler)
    mode = ("real Xinu @ " + args.xinu) if args.xinu else "soft Xinu (Py-I in-process)"
    print("Robot-Arm bridge — %s" % mode)
    print("  http://%s:%d/" % (args.host, args.port))
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        print("\nbye")


if __name__ == "__main__":
    main()
