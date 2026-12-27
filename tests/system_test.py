#!/usr/bin/env python3
"""Whole-system test: runs the real turretd with simulated hardware and drives
it through the web API, as the page does. Python standard library only.

  tests/system_test.py build/apps/turretd build/apps/turretctl [scenario...]

Each scenario starts its own turretd on a free port, so they run in parallel.
"""
import base64, concurrent.futures, http.client, json, math, os, signal, socket
import struct, subprocess, sys, tempfile, threading, time, traceback

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TURRETD, TURRETCTL = os.path.abspath(sys.argv[1]), os.path.abspath(sys.argv[2])


class Ws:
    """Minimal WebSocket client; a thread keeps the newest state."""

    def __init__(self, port):
        self.sock = socket.create_connection(("127.0.0.1", port), 5)
        key = base64.b64encode(os.urandom(16)).decode()
        self.sock.sendall((f"GET /ws HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\nOrigin: http://127.0.0.1:{port}\r\n"
                           "Upgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Version: 13\r\n"
                           f"Sec-WebSocket-Key: {key}\r\n\r\n").encode())
        self.file = self.sock.makefile("rb")
        assert b"101" in self.file.readline()
        while self.file.readline() != b"\r\n":
            pass
        self.state, self.states, self.results, self.next_id = None, 0, {}, 0
        self.cv = threading.Condition()
        self.pinging = True
        threading.Thread(target=self._read, daemon=True).start()
        threading.Thread(target=self._ping, daemon=True).start()

    def _frame(self, op, data):
        mask = os.urandom(4)
        n = len(data)
        head = bytes([0x80 | op]) + (bytes([0x80 | n]) if n < 126 else bytes([0xFE]) + struct.pack(">H", n))
        self.sock.sendall(head + mask + bytes(b ^ mask[i % 4] for i, b in enumerate(data)))

    def _read(self):
        try:
            while True:
                a, b = self.file.read(2)
                n = b & 127
                if n == 126: n = struct.unpack(">H", self.file.read(2))[0]
                elif n == 127: n = struct.unpack(">Q", self.file.read(8))[0]
                data = self.file.read(n)
                if a & 15 == 9: self._frame(10, data)
                if a & 15 != 1: continue
                m = json.loads(data)
                with self.cv:
                    if m["type"] == "state": self.state, self.states = m, self.states + 1
                    elif m["type"] == "result": self.results[m["id"]] = m
                    self.cv.notify_all()
        except (OSError, ValueError):
            pass

    def _ping(self):
        while self.pinging:
            try: self.send(type="ping")
            except OSError: return
            time.sleep(0.5)

    def send(self, **m): self._frame(1, json.dumps(m).encode())

    def ask(self, **m):
        with self.cv:
            self.next_id += 1
            i = self.next_id
        self.send(id=i, **m)
        with self.cv:
            assert self.cv.wait_for(lambda: i in self.results, 5), f"no result for {m}"
            return self.results[i]

    def until(self, what, test, timeout=5):
        t0 = time.monotonic()
        with self.cv:
            ok = self.cv.wait_for(lambda: self.state and test(self.state), timeout)
        assert ok, f"timed out: {what}; motion={self.state and self.state['motion']}"
        return time.monotonic() - t0

    def close(self):
        self.pinging = False
        self.sock.shutdown(socket.SHUT_RDWR)
        self.sock.close()


class Turret:
    running = []

    def __init__(self, cams, extra="", motion=", check_position: false"):
        self.dir = tempfile.TemporaryDirectory(prefix="turret-system-")
        d = self.dir.name
        with socket.socket() as s:
            s.bind(("127.0.0.1", 0))
            self.port = s.getsockname()[1]
        self.sock = f"{d}/loan.sock"
        with open(f"{d}/c.yaml", "w") as f:
            f.write(f"service: {{name: test, loan_socket: {self.sock}, state_dir: {d}/state}}\n"
                    f"motion: {{driver: sim, lost_source_disarm_s: 1{motion}}}\ninput: {{ps4_enabled: false}}\n"
                    f"cameras: {{driver: sim, sim_count: {cams}, snapshot_dir: {d}/snap, snapshot_min_free_mb: 1}}\n"
                    f"web: {{port: {self.port}, bind: 127.0.0.1, root: {ROOT}/web}}\n{extra}")
        self.log = open(f"{d}/log", "w+")
        self.proc = subprocess.Popen([TURRETD, "--config", f"{d}/c.yaml"], stderr=self.log, stdout=self.log)
        Turret.running.append(self.proc)
        for _ in range(100):
            assert self.proc.poll() is None, self.output()
            try:
                if self.http("GET", "/api/state")[0] == 200: return
            except OSError: pass
            time.sleep(0.1)
        raise AssertionError("turretd did not come up\n" + self.output())

    def http(self, method, path, timeout=5):
        c = http.client.HTTPConnection("127.0.0.1", self.port, timeout=timeout)
        c.request(method, path)
        r = c.getresponse()
        body = r.read()
        c.close()
        return r.status, body

    def stream(self, cam):
        s = socket.create_connection(("127.0.0.1", self.port), 5)
        s.sendall(f"GET /stream/{cam}?t=1 HTTP/1.1\r\nHost: 127.0.0.1:{self.port}\r\n\r\n".encode())
        return s

    def output(self):
        self.log.flush()
        return open(self.log.name).read()

    def stop(self):
        t0 = time.monotonic()
        self.proc.send_signal(signal.SIGTERM)
        assert self.proc.wait(10) == 0, self.output()
        assert time.monotonic() - t0 < 6, "slow shutdown"
        assert "stopped" in self.output()


def position():
    """The position check: refused until confirmed, and only once."""
    t = Turret(0, motion="")
    w = Ws(t.port)
    w.until("motors", lambda s: s["motion"]["state"] == "safe" and s["motion"]["confirm_position"])
    assert not w.ask(type="confirm_position", yaw=0, pitch=0)["ok"]   # needs control
    assert w.ask(type="acquire")["ok"]
    time.sleep(0.1)
    w.ask(type="arm")
    w.until("refused", lambda s: "confirm" in s["motion"]["fault"])
    assert w.state["motion"]["state"] == "safe"
    assert not w.ask(type="confirm_position")["ok"]
    assert w.ask(type="confirm_position", yaw=0, pitch=0)["ok"]
    w.until("confirmed", lambda s: not s["motion"]["confirm_position"])
    arm(w)
    t.stop()
    assert os.path.exists(f"{t.dir.name}/state/position"), t.output()
    return "refused, confirmed, saved"


def arm(w):
    assert w.ask(type="acquire")["ok"]
    w.until("control", lambda s: s["control"]["yours"])
    time.sleep(0.1)  # the source has to be seen at rest once
    assert w.ask(type="arm")["ok"]
    w.until("armed", lambda s: s["motion"]["state"] == "armed")


def jog(w, seconds, yaw, pitch):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        w.send(type="jog", yaw=yaw, pitch=pitch, fine=False)
        time.sleep(0.05)


def cameras(n):
    """n cameras: right modes, video, snapshot, on/off, settings; moving meanwhile."""
    t = Turret(n)
    w = Ws(t.port)
    w.until("motors", lambda s: s["motion"]["state"] == "safe")
    assert w.state["motion"]["simulated"] and not w.state["motion"]["fault"]
    mode = ["none", "mono", "stereo"][n]
    w.until(f"mode {mode}", lambda s: s["vision"]["mode"] == mode, 15)
    live = lambda s: [c["name"] for c in s["vision"]["cameras"] if c["state"] == "streaming" and c["fps"] > 5]
    names = [["right"], ["left", "right"]][n - 1] if n else []
    w.until("all streaming", lambda s: live(s) == names, 15)
    arm(w)
    worst = 0
    if n:
        streams = [t.stream(c) for c in names]
        for s in streams:
            s.settimeout(5)
            got = b""
            while b"\xff\xd8" not in got: got += s.recv(65536)
        # Restarting cameras must not disturb the armed motors.
        for i in range(4):
            assert w.ask(type="stream", on=bool(i % 2))["ok"]
            jog(w, 0.6, 0.3 if i % 2 else -0.3, 0)
            worst = max(worst, w.state["motion"]["loop_worst_ms"])
        w.until("streaming again", lambda s: live(s) == names, 10)
        assert w.ask(type="camera", camera="", settings={"width": 320, "height": 240})["ok"]
        w.until("new size", lambda s: all(c["roi"]["width"] == 320 for c in s["vision"]["cameras"] if c["name"] in names))
        assert not w.ask(type="camera", camera="", settings={"exposure_us": -5})["ok"]
        w.until("streaming after resize", lambda s: live(s) == names, 10)
        assert w.ask(type="snapshot")["ok"]
        w.until("snapshot", lambda s: s["vision"]["last_snapshot"], 10)
        time.sleep(0.3)
        shots = json.loads(t.http("GET", "/api/snapshots")[1])
        assert len(shots) == n, shots
        status, png = t.http("GET", "/snapshots/" + shots[0]["name"])
        assert status == 200 and png[:4] == b"\x89PNG"
    else:
        assert not w.ask(type="snapshot")["ok"]
    assert w.state["motion"]["state"] == "armed", w.state["motion"]
    # Measured over whole seconds, so there is no value right after the start.
    w.until("full loop rate", lambda s: s["motion"]["loop_hz"] > 180, 3)
    m = w.state["motion"]
    t.stop()
    return f"loop {m['loop_hz']:.0f} Hz, worst cycle {max(worst, m['loop_worst_ms']):.1f} ms, overruns {m['overruns']}"


def stop_under_load():
    """STOP by both routes while two videos play and another client is stalled."""
    t = Turret(2)
    w = Ws(t.port)
    w.until("stereo", lambda s: s["vision"]["mode"] == "stereo", 15)
    streams = [t.stream(c) for c in ("left", "right")]
    def drain(s):
        try:
            while s.recv(65536): pass
        except OSError: pass
    for s in streams: threading.Thread(target=drain, args=(s,), daemon=True).start()
    stalled = t.stream("left")  # never read from
    times = {"websocket": [], "http": []}
    for i in range(10):
        arm(w)
        jog(w, 0.3, 0.8 * (-1) ** (i // 2), 0)
        route = ("websocket", "http")[i % 2]
        t0 = time.monotonic()
        if route == "websocket": assert w.ask(type="disarm")["ok"]
        else: assert t.http("POST", "/api/stop", 2)[0] // 100 == 2
        times[route].append(time.monotonic() - t0)
        took = w.until("stopped", lambda s: s["motion"]["state"] == "safe", 1)
        assert took < 0.5, took
    stalled.close()
    t.stop()
    worst = {k: max(v) * 1000 for k, v in times.items()}
    assert max(worst.values()) < 300, worst
    return "slowest answer: " + ", ".join(f"{k} {v:.0f} ms" for k, v in worst.items())


def motion():
    """Limits, jog timeout, handover, browser vanishing."""
    t = Turret(0)
    w = Ws(t.port)
    w.until("motors", lambda s: s["motion"]["state"] == "safe")
    assert not w.ask(type="arm")["ok"]           # no control yet
    arm(w)
    peak = 0
    for yaw, pitch in ((1, 1), (-1, -1)):
        end = time.monotonic() + (3 if yaw > 0 else 5)
        while time.monotonic() < end:
            w.send(type="jog", yaw=yaw, pitch=pitch, fine=False)
            time.sleep(0.05)
            peak = max(peak, *(abs(w.state["motion"][a]["position"]) for a in ("yaw", "pitch")))
    assert 0.4 < peak <= 0.5, peak
    assert w.state["motion"]["state"] == "armed", w.state["motion"]
    jog(w, 0.4, 0.5, 0)                          # then silence: must stop by itself
    w.until("stops after silence", lambda s: s["motion"]["yaw"]["control"] == "hold", 1.5)

    w2 = Ws(t.port)
    assert not w2.ask(type="acquire")["ok"]
    assert not w2.ask(type="jog", yaw=1, pitch=0)["ok"]
    assert w2.ask(type="acquire", force=True)["ok"]
    w.until("old browser told", lambda s: not s["control"]["yours"])
    assert not w.ask(type="home")["ok"]
    time.sleep(0.2)
    jog(w2, 0.4, 0.5, 0)
    w2.close()                                   # vanishes while moving
    w.until("disarmed after the browser vanished", lambda s: s["motion"]["state"] == "safe", 4)
    t.stop()
    return f"furthest position {peak:.3f} rev"


def fire():
    """Aiming with the mouse, and the trigger."""
    t = Turret(0, extra="\ntrigger: {driver: sim}\n")
    w = Ws(t.port)
    duty = lambda s: s["motion"]["trigger"]["duty"]
    def press(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            w.send(type="trigger", value=1)
            time.sleep(0.05)
    w.until("motors", lambda s: s["motion"]["state"] == "safe" and s["motion"]["trigger"]["available"])
    assert w.ask(type="acquire")["ok"]
    press(0.4)
    assert duty(w.state) == 0, "fired while safe"
    for _ in range(8):                           # arm with the trigger held down
        w.send(type="trigger", value=1)
        w.send(type="arm")
        time.sleep(0.05)
    w.until("armed", lambda s: s["motion"]["state"] == "armed")
    press(0.4)
    assert duty(w.state) == 0, "fired without the trigger being let go after arming"
    w.send(type="trigger", value=0)
    time.sleep(0.1)

    for _ in range(50):                          # the mouse: 0.1 rev right, 0.05 up
        w.send(type="aim", yaw=0.002, pitch=0.001)
        time.sleep(0.02)
    w.until("follows the mouse", lambda s: abs(s["motion"]["yaw"]["position"] - 0.1) < 0.004
            and abs(s["motion"]["pitch"]["position"] - 0.05) < 0.004)
    press(0.4)
    assert abs(duty(w.state) - 0.55) < 1e-6 and w.state["motion"]["trigger"]["source"] == "web", w.state["motion"]
    w.until("off when the messages stop", lambda s: duty(s) == 0, 0.6)
    press(0.3)
    assert w.ask(type="disarm")["ok"]
    w.until("off when disarmed", lambda s: s["motion"]["state"] == "safe" and duty(s) == 0, 0.5)

    w.send(type="trigger", value=0)
    arm(w)
    time.sleep(0.1)                              # it has to be seen released once, too
    press(0.3)
    assert duty(w.state) > 0
    watcher = Ws(t.port)
    watcher.until("firing", lambda s: True)
    w.close()                                    # the page vanishes while firing
    watcher.until("off when the page is gone", lambda s: duty(s) == 0, 0.6)
    t.stop()
    return "aims, fires only when armed and pressed"


def track():
    """Lock on to balloons of the simulated scene and follow them (camera/sim_scene.cpp)."""
    t = Turret(1)
    w = Ws(t.port)
    w.until("streaming", lambda s: s["vision"]["cameras"][1]["state"] == "streaming" and s["motion"]["state"] == "safe", 10)
    crosshair = next((c["crosshair_x"], c["crosshair_y"]) for c in w.state["calibration"]["cameras"] if c["camera"] == "right")

    def lock(yaw, pitch):                        # where the scene's lens shows this direction
        m, px = w.state["motion"], 1455 * 2 * math.pi
        x = 1023.5 + (yaw - m["yaw"]["position"] - 0.6 / 360) * px
        y = 543.5 - (pitch - m["pitch"]["position"] + 0.4 / 360) * px
        assert w.ask(type="track", camera="right", x=x, y=y, steer=True)["ok"]

    def miss(s): return math.dist((s["track"]["x"], s["track"]["y"]), crosshair)

    def drifting():
        return 0.06 * math.sin(2 * math.pi * time.monotonic() / 16)

    assert w.ask(type="acquire")["ok"]
    lock(0.014, 0.012)                           # not armed: only looks
    w.until("watching", lambda s: s["track"]["state"] == "track" and not s["track"]["steering"])
    arm(w)
    time.sleep(0.5)
    assert abs(w.state["motion"]["yaw"]["position"]) < 0.001, "arming started a movement"
    lock(0.014, 0.012)
    w.until("on target", lambda s: s["track"]["steering"] and s["track"]["state"] == "track" and miss(s) < 3)
    assert w.state["motion"]["yaw"]["position"] > 0.008 and w.state["motion"]["source"] == "tracker"

    while abs(drifting()) > 0.015: time.sleep(0.02)
    lock(drifting(), 0.021)
    # The pitch tells it from the one before, which the last status may still be about.
    w.until("on the drifting one", lambda s: s["track"]["state"] == "track" and s["track"]["pitch"] > 0.0155 and miss(s) < 6)
    errors = []
    end = time.monotonic() + 8                   # turns round, and may pass behind the post
    while time.monotonic() < end:
        time.sleep(0.05)
        s = w.state
        assert s["track"]["state"] != "off", s["track"]
        assert s["motion"]["trigger"]["value"] == 0
        if s["track"]["state"] == "track": errors.append(miss(s))
    w.until("still on it", lambda s: s["track"]["steering"] and s["track"]["state"] == "track" and miss(s) < 8)
    mean = sum(errors) / len(errors)
    assert mean < 5, mean
    jog(w, 0.3, 0.3, 0)
    w.until("taken over", lambda s: s["motion"]["source"] == "web" and not s["track"]["steering"])
    t.stop()
    return f"{mean:.1f} pixels off on average"


def loans():
    """turretctl borrow against the running service."""
    t = Turret(1)
    w = Ws(t.port)
    w.until("motors and camera", lambda s: s["motion"]["state"] == "safe" and s["vision"]["mode"] == "mono", 15)
    ctl = [TURRETCTL, "--socket", t.sock, "borrow"]
    run = lambda *a: subprocess.run([*ctl, *a], capture_output=True, text=True, timeout=20)
    arm(w)
    r = run("motors", "--", "true")
    assert r.returncode == 125 and "armed" in r.stderr, r
    assert w.ask(type="disarm")["ok"]
    w.until("safe", lambda s: s["motion"]["state"] == "safe")
    p = subprocess.Popen([*ctl, "all", "--", "sleep", "30"], stderr=subprocess.DEVNULL)
    w.until("on loan", lambda s: s["motion"]["state"] == "on_loan" and s["vision"]["loaned_to"])
    w.ask(type="acquire")
    w.ask(type="arm")
    time.sleep(0.3)
    assert w.state["motion"]["state"] == "on_loan"
    p.kill()                                     # borrower crashes
    p.wait()
    w.until("back", lambda s: s["motion"]["state"] == "safe" and s["vision"]["mode"] == "mono", 10)
    r = run("cameras", "--", "sh", "-c", "exit 7")
    assert r.returncode == 7, r
    second = subprocess.run([TURRETD, "--config", f"{t.dir.name}/c.yaml"], capture_output=True, text=True, timeout=10)
    assert second.returncode != 0, "a second instance started"
    t.stop()
    return "refused while armed, returned after a crash"


SCENARIOS = {"no_camera": lambda: cameras(0), "one_camera": lambda: cameras(1), "two_cameras": lambda: cameras(2),
             "stop": stop_under_load, "motion": motion, "fire": fire, "track": track, "loans": loans, "position": position}

if __name__ == "__main__":
    wanted = sys.argv[3:] or list(SCENARIOS)
    failed = 0
    # Two at a time: more would measure how busy the Pi is, not the program.
    with concurrent.futures.ThreadPoolExecutor(2) as pool:
        jobs = {name: pool.submit(SCENARIOS[name]) for name in wanted}
        for name, job in jobs.items():
            try:
                print(f"ok    {name}: {job.result()}")
            except Exception as e:
                failed += 1
                where = [f.lineno for f in traceback.extract_tb(e.__traceback__) if f.filename == __file__][-1]
                print(f"FAIL  {name}, line {where}: {type(e).__name__}: {e}")
    for p in Turret.running:                     # a failed scenario leaves its own behind
        if p.poll() is None: p.kill()
    sys.stdout.flush()
    os._exit(1 if failed else 0)
