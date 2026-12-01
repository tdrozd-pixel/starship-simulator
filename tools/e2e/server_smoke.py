"""End-to-end smoke test for sim_server.

Run (after building Release):

    python -I tools/e2e/server_smoke.py [path/to/sim_server(.exe)]

Needs the `websocket-client` package. Starts the server on 127.0.0.1 and a free
port, checks the protocol described in docs/protocol/truth_stream.md (hello,
frames, restart, halted frame and heartbeat, a stalled client that must not
disturb a healthy one, the GNC page and /ws/telemetry (docs/protocol/telemetry_stream.md), the ground service (docs/protocol/ground_service.md,
with its --ground-selftest hook), /ws/camera (docs/protocol/camera_stream.md: hello, scene
frames, joining, restart, run_ended, --video-outage, a stalled camera client), the shared
WebSocket client cap, and a clean shutdown on Ctrl-Break / SIGINT), and kills
the server in all cases. Takes about three minutes. On a laptop on battery, keep the machine awake
(macOS: caffeinate -is): a maintenance sleep looks like a long stream stall. Exit code 0 means every check passed.
"""

import os
import signal
import socket
import struct
import subprocess
import sys
import http.client
import shutil
import tempfile
import time
import json
import math

import websocket  # pip install websocket-client

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
IS_WINDOWS = os.name == "nt"
failures = []


def check(cond, message):
    print(("  ok   " if cond else "  FAIL ") + message)
    if not cond:
        failures.append(message)


def default_server_path():
    exe = "sim_server.exe" if IS_WINDOWS else "sim_server"
    for sub in (os.path.join("build", "sim_server", "Release"), os.path.join("build", "sim_server")):
        candidate = os.path.join(ROOT, sub, exe)
        if os.path.exists(candidate):
            return candidate
    raise SystemExit("sim_server not found; build it first or pass its path")


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class Server:
    def __init__(self, exe, *args):
        self.port = free_port()
        # The server archives by default into ./archive/; tests always archive into a throwaway directory.
        self.scratch = None
        if "--archive-dir" not in args:
            self.scratch = tempfile.mkdtemp(prefix="sim_archive_")
            args = (*args, "--archive-dir", self.scratch)
        self.log = tempfile.NamedTemporaryFile("w+", delete=False, suffix=".log")
        flags = subprocess.CREATE_NEW_PROCESS_GROUP if IS_WINDOWS else 0
        self.proc = subprocess.Popen(
            [exe, "--host", "127.0.0.1", "--port", str(self.port), *args],
            stdout=self.log, stderr=subprocess.STDOUT, creationflags=flags)
        deadline = time.time() + 10
        while time.time() < deadline:
            try:
                socket.create_connection(("127.0.0.1", self.port), timeout=0.2).close()
                return
            except OSError:
                time.sleep(0.05)
        raise RuntimeError("server did not start")

    def url(self):
        return f"ws://127.0.0.1:{self.port}/ws/truth"

    def tlm_url(self):
        return f"ws://127.0.0.1:{self.port}/ws/telemetry"

    def cam_url(self):
        return f"ws://127.0.0.1:{self.port}/ws/camera"

    def output(self):
        self.log.flush()
        with open(self.log.name) as f:
            return f.read()

    def stop_gracefully(self, timeout=2.0):
        """Ctrl-Break (Windows) or SIGINT; returns (exit_code, seconds)."""
        t0 = time.time()
        self.proc.send_signal(signal.CTRL_BREAK_EVENT if IS_WINDOWS else signal.SIGINT)
        try:
            code = self.proc.wait(timeout=timeout + 8)
        except subprocess.TimeoutExpired:
            code = None
        return code, time.time() - t0

    def kill(self):
        if self.proc.poll() is None:
            self.proc.kill()
            self.proc.wait()
        if self.scratch:
            shutil.rmtree(self.scratch, ignore_errors=True)
        self.log.close()
        try:
            os.unlink(self.log.name)
        except OSError:
            pass


def decode(data):
    assert len(data) == 328, f"frame is {len(data)} bytes"
    assert data[:4] == b"SSTR", data[:4]
    version, mtype, run_id, flags, step = struct.unpack_from("<HHIIQ", data, 4)
    sim_time, = struct.unpack_from("<d", data, 24)
    eng_thr = struct.unpack_from("<6d", data, 176)
    gim_p = struct.unpack_from("<3d", data, 224)
    gim_y = struct.unpack_from("<3d", data, 248)
    running = [(flags >> (3 + i)) & 1 for i in range(6)]
    arm = struct.unpack_from("<2d", data, 272)
    tower_state, catch_result = struct.unpack_from("<II", data, 288)
    flap = struct.unpack_from("<4d", data, 296)
    return {"flap": flap, "arm": arm, "tower_state": tower_state, "catch_result": catch_result, "version": version, "type": mtype, "run": run_id, "flags": flags, "step": step, "t": sim_time,
            "eng_thr": eng_thr, "gim_p": gim_p, "gim_y": gim_y, "running": running}


def recv(ws):
    """Returns ('text', dict) or ('bin', frame dict)."""
    op, data = ws.recv_data()
    if op == websocket.ABNF.OPCODE_TEXT:
        return "text", json.loads(data)
    return "bin", decode(data)


def test_basic_and_restart(exe):
    print("basic stream, restart ordering and rate limit")
    srv = Server(exe)
    try:
        ws = websocket.create_connection(srv.url(), timeout=10)
        kind, hello = recv(ws)
        check(kind == "text" and hello["type"] == "hello" and hello["protocol"] == 4, "hello received")
        check(hello["scenario"] == "hop" and hello["baseRateHz"] == 1000 and hello["snapshotRateHz"] == 100,
              "hello rates")
        check(hello["vehicle"]["name"].startswith("Starship") and hello["vehicle"]["length"] > 0,
              "hello vehicle")
        check(hello.get("epochUtc") == "2026-11-26T12:30:00Z" and abs(hello.get("epochJd", 0) - 2461371.020833333) < 1e-6,
              "hello epoch (default)")
        tower = hello.get("tower")
        check(isinstance(tower, dict), "hello has a tower object")
        for key in ("mastHalfWidth", "mastHeight", "hingeHalfSpacing", "hingeSetback", "armLength", "armHalfWidth",
                    "armThickness", "railHeight", "armOpenAngle", "armClosedAngle", "pinHeight", "pinOffset"):
            check(isinstance(tower.get(key), (int, float)) and math.isfinite(tower[key]) and tower[key] > 0,
                  f"tower.{key} positive finite")
        for key in ("position", "approachDir"):
            check(isinstance(tower.get(key), list) and len(tower[key]) == 2
                  and all(math.isfinite(x) for x in tower[key]), f"tower.{key} is [e, n]")
        check(abs(math.hypot(*tower["approachDir"]) - 1.0) < 1e-3, "tower.approachDir is a unit vector")
        check(tower["armOpenAngle"] < math.pi / 2 and tower["armClosedAngle"] < math.pi / 2
              and tower["railHeight"] < tower["mastHeight"] and tower["pinOffset"] < tower["hingeHalfSpacing"],
              "tower values sane")
        frames = []
        while len(frames) < 100:
            kind, m = recv(ws)
            if kind == "bin":
                frames.append(m)
        steps = [f["step"] for f in frames]
        check(all(f["version"] == 4 and f["type"] == 1 for f in frames), "version/type fields")
        check(all(all(abs(a - math.radians(45.0)) < 1e-12 for a in f["flap"]) for f in frames),
              "flap angles hold the 45 deg default (the hop does not command the flaps)")
        check(all(all(math.isfinite(a) for a in f["arm"]) and f["tower_state"] <= 4 and f["catch_result"] <= 3
                  for f in frames), "arm angles finite, tower state and catch result valid")
        check(all(len(f["eng_thr"]) == 6 and all(math.isfinite(x) for x in f["eng_thr"] + f["gim_p"] + f["gim_y"])
                  for f in frames), "per-engine fields finite")
        check(all(not any(f["running"][3:]) for f in frames), "RVacs never run in the hop")
        check(all(0 <= x <= 1.0001 for f in frames for x in f["eng_thr"]), "engine throttle in range")
        check(all(b - a == 10 for a, b in zip(steps, steps[1:])), "100 frames, step strictly +10")
        check(steps[0] == 0, "run waited for the client: first step is 0")
        run = frames[0]["run"]
        check(run == hello["runId"] or hello["runId"] == 0, "hello runId consistent")

        # Two restarts back to back: the second is rate limited.
        ws.send(json.dumps({"type": "restart"}))
        ws.send(json.dumps({"type": "restart"}))
        started = []
        new_frames = []
        old_after_new = False
        t0 = time.time()
        while time.time() - t0 < 4:
            kind, m = recv(ws)
            if kind == "text" and m["type"] == "run_started":
                started.append(m["runId"])
            elif kind == "bin":
                if m["run"] == run + 1:
                    new_frames.append(m["step"])
                elif new_frames:
                    old_after_new = True
        check(started == [run + 1], f"exactly one run_started, runId+1 (got {started})")
        check(new_frames and new_frames[0] == 0, "new run steps restart at 0")
        check(not old_after_new, "no old-run frame after the first new-run frame")
        ws.close()
    finally:
        srv.kill()


def test_halted_and_heartbeat(exe):
    print("halted frame and heartbeat at --time-scale 20")
    srv = Server(exe, "--time-scale", "20")
    try:
        ws = websocket.create_connection(srv.url(), timeout=10)
        recv(ws)
        last_periodic = None
        halted_times = []
        halted_step = None
        t0 = time.time()
        while time.time() - t0 < 30 and len(halted_times) < 4:
            kind, m = recv(ws)
            if kind != "bin":
                continue
            if m["flags"] & 4:
                halted_times.append(time.time())
                halted_step = m["step"] if halted_step is None else halted_step
            else:
                last_periodic = m["step"]
        check(halted_step is not None, "halted frame (flag bit 2) arrived")
        check(halted_step is not None and halted_step > last_periodic, "halted step > last periodic step")
        gaps = [b - a for a, b in zip(halted_times, halted_times[1:])]
        check(len(gaps) >= 3 and all(0.8 < g < 1.3 for g in gaps), f"~1 Hz heartbeat (gaps {[round(g, 2) for g in gaps]})")
        ws.close()
    finally:
        srv.kill()


def test_stalled_client_and_shutdown(exe):
    print("stalled client must not disturb a healthy client; clean shutdown")
    srv = Server(exe)
    try:
        # Stalled: connects, completes the handshake, never reads, tiny receive buffer.
        stalled = websocket.create_connection(
            srv.url(), timeout=10, sockopt=[(socket.SOL_SOCKET, socket.SO_RCVBUF, 1024)])
        good = websocket.create_connection(srv.url(), timeout=10)
        stamps = []
        steps = []
        t0 = time.time()
        while time.time() - t0 < 15:
            kind, m = recv(good)
            if kind == "bin" and not m["flags"] & 4:
                stamps.append(time.time())
                steps.append(m["step"])
        rate = len(stamps) / (stamps[-1] - stamps[0]) if len(stamps) > 1 else 0
        gaps = [b - a for a, b in zip(stamps, stamps[1:])]
        check(95 <= rate <= 105, f"healthy client sees ~100 Hz for 15 s (got {rate:.1f} Hz)")
        check(max(gaps) < 0.5, f"no stall longer than 0.5 s (max gap {max(gaps):.3f} s)")
        check(all(b - a == 10 for a, b in zip(steps, steps[1:])), "healthy client lost no frames")

        code, seconds = srv.stop_gracefully()
        out = srv.output()
        check(code == 0, f"exit code 0 (got {code})")
        check(seconds < 2.0, f"shutdown within 2 s with a stalled client (took {seconds:.2f} s)")
        check("Shutting down" in out, "shutdown line printed")
        print("  server output tail:", " | ".join(out.strip().splitlines()[-3:]))
        stalled.close()
    finally:
        srv.kill()


APIDS = {"fsw_status": 256, "mission_config": 257, "navigation": 272,
         "guidance_control": 288, "actuator_feedback": 304, "gnss": 320,
         "engine_status": 336, "catch_status": 352, "catch_config": 353, "flap_status": 305}


def decode_ground(data):
    """Returns the ground frame as a dict; asserts the header contract."""
    assert len(data) >= 24, f"frame is {len(data)} bytes"
    assert data[:4] == b"STLM", data[:4]
    version, ftype, run_id, plen, reserved = struct.unpack_from("<HHIHH", data, 4)
    ground_time, = struct.unpack_from("<d", data, 16)
    assert version == 1 and ftype == 1 and reserved == 0, (version, ftype, reserved)
    assert len(data) == 24 + plen, (len(data), plen)
    pkt = data[24:]
    apid = ((pkt[0] & 0x07) << 8) | pkt[1]
    seq = ((pkt[2] & 0x3F) << 8) | pkt[3]
    data_len, = struct.unpack_from(">H", pkt, 4)
    return {"run": run_id, "t": ground_time, "apid": apid, "seq": seq, "version": pkt[0] >> 5,
            "sec_hdr": (pkt[0] >> 3) & 1, "len_ok": len(pkt) == 7 + data_len}


def recv_tlm(ws):
    op, data = ws.recv_data()
    if op == websocket.ABNF.OPCODE_TEXT:
        return "text", json.loads(data)
    return "bin", decode_ground(data)


def http_get(port, path):
    conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
    conn.request("GET", path)
    resp = conn.getresponse()
    body = resp.read()
    result = (resp.status, resp.getheader("Location"), body)
    conn.close()
    return result


def test_telemetry_stream(exe):
    print("gnc page and telemetry stream")
    srv = Server(exe)
    try:
        status, _, body = http_get(srv.port, "/gnc/")
        check(status == 200 and len(body) > 0, f"GET /gnc/ is 200 (got {status})")
        status, location, _ = http_get(srv.port, "/gnc")
        print(f"  info: /gnc answers {status}" + (f" -> {location}" if location else ""))
        check(status in (301, 302, 307, 308) and location == "/gnc/", "GET /gnc redirects to /gnc/ (relative)")

        ws = websocket.create_connection(srv.tlm_url(), timeout=10)
        kind, hello = recv_tlm(ws)
        check(kind == "text" and hello["type"] == "hello" and hello["stream"] == "telemetry"
              and hello["protocol"] == 1, "telemetry hello")
        check(hello["apids"] == APIDS, "hello apids map")
        frames = []
        started = []
        t0 = time.time()
        while time.time() - t0 < 3.0:
            kind, m = recv_tlm(ws)
            if kind == "bin":
                frames.append(m)
            elif m["type"] == "run_started":
                started.append(m["runId"])
        check(len(frames) > 100, f"ground frames arrive ({len(frames)} in 3 s)")
        check(all(f["version"] == 0 and f["sec_hdr"] == 1 and f["len_ok"] for f in frames),
              "valid CCSDS primary headers and length fields")
        seen = {f["apid"] for f in frames}
        # Catch packets only flow while the flight software emits them; the hello map lists them regardless.
        core_apids = [v for k, v in APIDS.items() if not k.startswith("catch_")]
        check(set(core_apids) <= seen, f"all core APIDs seen (got {sorted(seen)})")
        run = frames[0]["run"]
        check(all(f["run"] == run for f in frames) and (not started or started == [run]), "single run id")
        check(all(b["t"] >= a["t"] for a, b in zip(frames, frames[1:])), "ground time nondecreasing")
        gaps = 0
        for apid in core_apids:
            seqs = [f["seq"] for f in frames if f["apid"] == apid]
            ok = all(0 < (b - a) % 16384 < 8192 for a, b in zip(seqs, seqs[1:]))
            check(ok, f"APID {apid}: sequence counts increase")
            gaps += sum(((b - a) % 16384) - 1 for a, b in zip(seqs, seqs[1:]))
        check(gaps <= 2, f"sequence gaps are rare ({gaps})")

        # A second client joining mid-run gets hello, then the current value table at once.
        ws2 = websocket.create_connection(srv.tlm_url(), timeout=10)
        t_join = time.time()
        kind, hello2 = recv_tlm(ws2)
        check(kind == "text" and hello2["stream"] == "telemetry" and hello2["runId"] == run,
              "second client: hello with the current run id")
        replay = []
        while len(replay) < 6:
            kind, m = recv_tlm(ws2)
            if kind == "bin":
                replay.append(m)
        check(time.time() - t_join < 1.0, "replay arrives immediately")
        check(len({f["apid"] for f in replay}) >= 4,
              f"replay holds several distinct APIDs ({sorted({f['apid'] for f in replay})})")
        check(all(f["run"] == run for f in replay), "replay is the current run")
        ws2.close()
        ws.close()
    finally:
        srv.kill()


def test_stalled_telemetry_client(exe):
    print("stalled telemetry client must not disturb healthy truth and telemetry clients")
    srv = Server(exe)
    try:
        stalled = websocket.create_connection(
            srv.tlm_url(), timeout=10, sockopt=[(socket.SOL_SOCKET, socket.SO_RCVBUF, 1024)])
        truth = websocket.create_connection(srv.url(), timeout=10)
        tlm = websocket.create_connection(srv.tlm_url(), timeout=10)
        truth.settimeout(0.01)
        tlm.settimeout(0.01)
        truth_stamps, tlm_stamps, truth_steps = [], [], []
        t0 = time.time()
        while time.time() - t0 < 12:
            for ws, stamps, kind_fn in ((truth, truth_stamps, recv), (tlm, tlm_stamps, recv_tlm)):
                try:
                    kind, m = kind_fn(ws)
                except (websocket.WebSocketTimeoutException, socket.timeout):
                    continue
                if kind == "bin":
                    stamps.append(time.time())
                    if ws is truth and not m["flags"] & 4:
                        truth_steps.append(m["step"])

        def worst_gap(stamps):
            return max(b - a for a, b in zip(stamps, stamps[1:]))

        truth_rate = len(truth_stamps) / (truth_stamps[-1] - truth_stamps[0])
        check(95 <= truth_rate <= 105, f"healthy truth client ~100 Hz (got {truth_rate:.1f})")
        check(worst_gap(truth_stamps) < 0.5, f"truth: no stall longer than 0.5 s ({worst_gap(truth_stamps):.3f})")
        check(all(b - a == 10 for a, b in zip(truth_steps, truth_steps[1:])), "truth client lost no frames")
        check(len(tlm_stamps) > 12 * 100, f"healthy telemetry client keeps receiving ({len(tlm_stamps)} frames)")
        check(worst_gap(tlm_stamps) < 0.5, f"telemetry: no stall longer than 0.5 s ({worst_gap(tlm_stamps):.3f})")
        code, seconds = srv.stop_gracefully()
        # Healthy clients that stop reading at shutdown make civetweb take about 2 s to close
        # (same for two truth clients), so the bound here is looser than the 2 s one-client case.
        check(code == 0 and seconds < 3.5,
              f"clean shutdown with a stalled telemetry client (code {code}, {seconds:.2f} s)")
        print("  server output tail:", " | ".join(srv.output().strip().splitlines()[-3:]))
        stalled.close()
        truth.close()
        tlm.close()
    finally:
        srv.kill()


def http_get_full(port, path):
    """Returns (status, headers dict with lower-case names, body)."""
    conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
    conn.request("GET", path)
    resp = conn.getresponse()
    body = resp.read()
    headers = {k.lower(): v for k, v in resp.getheaders()}
    conn.close()
    return resp.status, headers, body


def split_frames(body):
    """Splits a history body into decoded ground frames plus their onboard times."""
    frames, pos = [], 0
    while pos + 24 <= len(body):
        plen, = struct.unpack_from("<H", body, pos + 12)
        raw = body[pos:pos + 24 + plen]
        f = decode_ground(raw)
        sec, frac = struct.unpack_from(">IH", raw, 24 + 6)
        f["onboard"] = sec + frac / 65536.0
        frames.append(f)
        pos += 24 + plen
    return frames, pos == len(body)


def read_until(ws, pred, timeout):
    """Reads telemetry messages until pred(kind, msg) is true; returns that message or None."""
    deadline = time.time() + timeout
    ws.settimeout(0.5)
    while time.time() < deadline:
        try:
            kind, m = recv_tlm(ws)
        except (websocket.WebSocketTimeoutException, socket.timeout):
            continue
        if pred(kind, m):
            return m
    return None


def test_ground_service(exe):
    print("ground service: join state, link, acknowledgements, history, archive")
    archive_dir = tempfile.mkdtemp(prefix="sim_archive_")
    srv = Server(exe, "--ground-selftest", "--archive-dir", archive_dir)
    stalled = None
    try:
        ws = websocket.create_connection(srv.tlm_url(), timeout=10)
        kind, hello = recv_tlm(ws)
        check(kind == "text" and hello.get("ground") == 1, "hello carries ground protocol 1")
        check(isinstance(hello.get("dictionaryHash"), int) and isinstance(hello.get("dictionaryVersion"), int),
              "hello carries dictionaryVersion and dictionaryHash")
        stale = hello.get("stale", {})
        check(set(stale) == {str(v) for v in APIDS.values()} and all(v >= 1.0 for v in stale.values()),
              "hello.stale has a threshold per APID")

        # Let the run get going, then join a second client mid-run.
        time.sleep(3.0)
        ws2 = websocket.create_connection(srv.tlm_url(), timeout=10)
        kind, hello2 = recv_tlm(ws2)
        run = hello2["runId"]
        check(kind == "text" and run >= 1, f"second client joins run {run}")
        order = []
        state = read_until(ws2, lambda k, m: order.append(k if k == "bin" else m["type"]) or
                           (k == "text" and m["type"] == "state"), 3.0)
        check(state is not None, "state message arrives after hello and the value table")
        if state is not None:
            check(state["runId"] == run and "lastEventSeq" in state and isinstance(state["alarms"], list),
                  "state has runId, alarms and lastEventSeq")
            check(order and order[0] == "bin", "value table frames precede state")
            check(set(state["link"]["apids"]) == {str(v) for v in APIDS.values()}, "state.link lists every APID")
        link = read_until(ws2, lambda k, m: k == "text" and m["type"] == "link" and
                          all(a["state"] == "ok" for a in m["apids"].values()), 12.0)
        check(link is not None, "link message reports all 10 APIDs ok")
        if link is not None:
            check(all(a["received"] > 0 and a["lost"] >= 0 for a in link["apids"].values()), "link counts per APID")
            check(link["lossPercent"] < 2.0, f"link loss is small ({link['lossPercent']})")

        # Synthetic alarm through the test hook, acknowledged by the second client.
        status, _, _ = http_get(srv.port, "/api/v1/selftest/alarm")
        check(status == 200, "selftest hook raises an alarm")
        raised = read_until(ws2, lambda k, m: k == "text" and m["type"] == "alarm" and
                            m["alarm"]["key"] == "selftest.synthetic", 5.0)
        check(raised is not None and raised["kind"] == "raised" and raised["alarm"]["state"] == "active_unack",
              "alarm raised message")
        if raised is not None:
            ws2.send(json.dumps({"type": "ack", "alarmId": 424242}))
            rej = read_until(ws2, lambda k, m: k == "text" and m["type"] == "ack_rejected", 3.0)
            check(rej is not None and rej["reason"] == "unknown_alarm" and rej["alarmId"] == 424242,
                  "ack of an unknown alarm is rejected")
            ws2.send(json.dumps({"type": "ack", "alarmId": raised["alarm"]["id"]}))
            acked = read_until(ws2, lambda k, m: k == "text" and m["type"] == "alarm" and
                               m["kind"] == "acknowledged", 3.0)
            check(acked is not None and acked["alarm"]["state"] == "active_ack"
                  and acked["eventSeq"] > raised["eventSeq"], "acknowledged event follows the ack")
            other = read_until(ws, lambda k, m: k == "text" and m["type"] == "ack_rejected", 1.0)
            check(other is None, "ack_rejected goes only to the client that sent the ack")
            status, _, body = http_get(srv.port, f"/api/v1/alarms?since={raised['eventSeq'] - 1}")
            events = json.loads(body)
            check(status == 200 and [e["kind"] for e in events["events"]][:2] == ["raised", "acknowledged"],
                  "/api/v1/alarms lists the events in order")
            check(events["next"] == acked["eventSeq"], "alarms next is the highest eventSeq")

        # History with a stalled telemetry client attached.
        stalled = websocket.create_connection(
            srv.tlm_url(), timeout=10, sockopt=[(socket.SOL_SOCKET, socket.SO_RCVBUF, 1024)])
        time.sleep(1.0)
        t0 = time.time()
        status, headers, body = http_get_full(srv.port, "/api/v1/history?apid=272&points=100&rank=navigation.positionSigmaEast")
        dt = time.time() - t0
        check(status == 200 and dt < 2.0, f"history answers with a stalled client attached ({dt:.2f} s)")
        frames, whole = split_frames(body)
        check(whole and 0 < len(frames) <= 100, f"history returns at most points frames ({len(frames)})")
        check(headers.get("x-returned") == str(len(frames)), "X-Returned matches the body")
        check(int(headers.get("x-matched", "-1")) >= len(frames), "X-Matched is at least X-Returned")
        check(headers.get("x-decimated") == ("1" if int(headers["x-matched"]) > len(frames) else "0"), "X-Decimated")
        check(headers.get("content-type") == "application/octet-stream", "history content type")
        check(all(f["apid"] == 272 and f["run"] == run for f in frames), "history frames are APID 272 of the run")
        check(all(b["onboard"] > a["onboard"] for a, b in zip(frames, frames[1:])), "onboard time is monotone")
        status, _, _ = http_get(srv.port, "/api/v1/history")
        check(status == 400, "history without apid is 400")
        status, _, body = http_get(srv.port, "/api/v1/history?apid=272&run=9999")
        check(status == 404 and json.loads(body)["error"] == "not_found", "history of an unknown run is 404")
        status, _, body = http_get(srv.port, "/api/v1/runs")
        runs = json.loads(body)
        check(status == 200 and runs["current"] == run and runs["runs"][0]["current"] is True
              and runs["runs"][0]["packets"] > 0, "/api/v1/runs lists the current run")

        # The archive file exists with its magic and run id.
        files = [f for f in os.listdir(archive_dir) if f.endswith(".tlmarc")]
        check(len(files) == 1 and files[0].startswith(f"run{run}_"), f"archive file for run {run} ({files})")
        if files:
            with open(os.path.join(archive_dir, files[0]), "rb") as f:
                head = f.read(64)
            check(len(head) == 64 and head[:8] == b"STLMARC1", "archive magic STLMARC1")
            check(struct.unpack_from("<HHI", head, 8) == (1, 64, run), "archive formatVersion, headerSize and run id")
        ws.close()
        ws2.close()
        code, seconds = srv.stop_gracefully()
        check(code == 0, f"clean shutdown with the ground service (code {code}, {seconds:.2f} s)")
    finally:
        if stalled is not None:
            stalled.close()
        srv.kill()
        shutil.rmtree(archive_dir, ignore_errors=True)


SCENE_SIZE = 160
LINK_LATENCY = {0: (0.250, 0.020), 1: (0.080, 0.005)}  # mean, jitter [s]
WS_CLIENT_CAP = 48


def decode_scene(data):
    """Returns the scene frame as a dict; asserts the header contract."""
    assert len(data) == SCENE_SIZE, f"scene frame is {len(data)} bytes"
    assert data[:4] == b"SCAM", data[:4]
    version, mtype, run_id, link, run_mask, flags, reserved, seq, ok_mask = struct.unpack_from("<HHIBBBBII", data, 4)
    assert version == 1 and mtype == 1 and reserved == 0 and data[152:] == bytes(8), (version, mtype, reserved)
    capture, receive = struct.unpack_from("<2d", data, 24)
    floats = struct.unpack_from("<18f", data, 64) + struct.unpack_from("<4f", data, 136)
    return {"run": run_id, "link": link, "run_mask": run_mask, "flags": flags, "seq": seq, "ok_mask": ok_mask,
            "capture": capture, "receive": receive, "position": struct.unpack_from("<3d", data, 40),
            "attitude": floats[0:4], "throttle": floats[4:10], "gimbal": floats[10:16], "arm": floats[16:18],
            "flap": floats[18:22], "floats": floats}


def recv_cam(ws):
    op, data = ws.recv_data()
    if op == websocket.ABNF.OPCODE_TEXT:
        return "text", json.loads(data)
    return "bin", decode_scene(data)


def collect_cam(ws, seconds):
    """Everything a camera client receives within `seconds`, as (kind, message) pairs."""
    out = []
    deadline = time.time() + seconds
    ws.settimeout(0.2)
    while time.time() < deadline:
        try:
            out.append(recv_cam(ws))
        except (websocket.WebSocketTimeoutException, socket.timeout):
            continue
    ws.settimeout(10)
    return out


def missing_seqs(frames):
    seen = {f["seq"] for f in frames}
    return set(range(max(seen) + 1)) - seen if seen else set()


def test_camera_stream(exe):
    print("camera stream: hello, scene frames, joining, restart")
    srv = Server(exe)
    try:
        status, _, body = http_get(srv.port, "/cameras/")
        check(status == 200 and b"main.js" in body, f"GET /cameras/ is 200 (got {status})")
        status, location, _ = http_get(srv.port, "/cameras")
        check(status in (301, 302, 307, 308) and location == "/cameras/", f"GET /cameras redirects to /cameras/ (relative, {location})")
        status, location, _ = http_get(srv.port, "/cameras?preset=prop&embed=1")
        check(location == "/cameras/?preset=prop&embed=1", f"the /cameras redirect keeps the query string ({location})")

        ws = websocket.create_connection(srv.cam_url(), timeout=10)
        kind, hello = recv_cam(ws)
        check(kind == "text" and hello["type"] == "hello" and hello["stream"] == "camera" and hello["protocol"] == 1
              and hello["frameRateHz"] == 25 and hello["timeScale"] == 1, "camera hello")
        check([(l["id"], l["name"], l["frozenAfter"], l["noSignalAfter"]) for l in hello["links"]]
              == [(0, "vehicle", 0.2, 2), (1, "ground", 0.2, 2)], "hello links")
        cameras = hello["cameras"]
        ids = ["engine_bay_a", "engine_bay_b", "aft_down", "pin_left", "pin_right", "pad_wide", "tower_top",
               "tower_arm", "tracker"]
        check([c["id"] for c in cameras] == ids and [c["index"] for c in cameras] == list(range(9)),
              "hello camera catalog ids and indices")
        keys = {"index", "id", "name", "link", "mount", "position", "target", "up", "vfovDeg", "near", "far",
                "width", "height", "track", "presets"}
        check(all(set(c) == keys and c["link"] == (0 if c["mount"] == "body" else 1) and c["presets"]
                  and set(c["presets"]) <= {"flight", "prop", "gnc", "struct"} for c in cameras),
              "every camera object has the contract keys")
        pin = hello["tower"]["pinHeight"]
        check(all(abs(cameras[i]["target"][2] - pin) < 1e-3 and abs(cameras[i]["position"][2] - pin - 5) < 1e-3
                  for i in (3, 4)), f"pin cameras follow the catch pin height ({pin} m)")

        truth = websocket.create_connection(srv.url(), timeout=10)
        _, truth_hello = recv(truth)
        check(hello["vehicle"] == truth_hello["vehicle"] and hello["tower"] == truth_hello["tower"],
              "vehicle and tower match the truth hello")
        truth.close()

        messages = collect_cam(ws, 5.0)
        frames = [m for k, m in messages if k == "bin"]
        started = [m["runId"] for k, m in messages if k == "text" and m["type"] == "run_started"]
        run = frames[0]["run"]
        check(started == [run] and messages[0][0] == "text", f"run_started precedes the first frame ({started})")
        check(all(f["run"] == run and f["ok_mask"] == 0x1FF and f["flags"] <= 7 and f["run_mask"] <= 0x3F
                  and all(math.isfinite(x) for x in f["floats"] + f["position"]) for f in frames),
              "frame fields valid")
        for link, (latency, jitter) in LINK_LATENCY.items():
            own = [f for f in frames if f["link"] == link]
            seqs = [f["seq"] for f in own]
            span = own[-1]["capture"] - own[0]["capture"]
            rate = (own[-1]["seq"] - own[0]["seq"]) / span if span > 0 else 0
            check(len(own) > 100 and own[0]["seq"] <= 1 and all(b > a for a, b in zip(seqs, seqs[1:])),
                  f"link {link}: frames from the start, frameSeq increasing ({len(own)})")
            check(abs(rate - 25) < 0.01 and all(abs(f["capture"] - 0.04 * f["seq"]) < 1e-9 for f in own),
                  f"link {link}: captured at 25 Hz of sim time")
            delays = [f["receive"] - f["capture"] for f in own]
            check(all(latency - jitter - 1e-9 <= d <= latency + jitter + 0.010001 for d in delays),
                  f"link {link}: delay {min(delays):.3f} to {max(delays):.3f} s")
            check(len(missing_seqs(own)) <= 5, f"link {link}: few frames lost ({len(missing_seqs(own))})")

        # A client joining mid-run gets hello and the latest frame of each link at once.
        ws2 = websocket.create_connection(srv.cam_url(), timeout=10)
        t_join = time.time()
        kind, hello2 = recv_cam(ws2)
        first = [recv_cam(ws2), recv_cam(ws2)]
        check(kind == "text" and hello2["type"] == "hello" and hello2["runId"] == run, "joiner: hello with the run id")
        check([k for k, _ in first] == ["bin", "bin"] and [m["link"] for _, m in first] == [0, 1]
              and all(m["run"] == run and m["capture"] > 3.0 for _, m in first) and time.time() - t_join < 1.0,
              "joiner: latest frame of both links immediately")

        # Client messages are ignored: a camera client cannot restart the run.
        ws.send(json.dumps({"type": "restart"}))
        after = collect_cam(ws, 1.0)
        check(all(k == "bin" and m["run"] == run for k, m in after), "client messages are ignored")

        # Restart (from the truth stream).
        truth = websocket.create_connection(srv.url(), timeout=10)
        truth.send(json.dumps({"type": "restart"}))
        messages = collect_cam(ws, 2.0)
        truth.close()
        marks = [i for i, (k, m) in enumerate(messages) if k == "text"]
        check(len(marks) == 1 and messages[marks[0]][1] == {"type": "run_started", "runId": run + 1},
              "restart: exactly one run_started and no run_ended")
        if len(marks) == 1:
            old = [m for k, m in messages[:marks[0]] if k == "bin"]
            new = [m for k, m in messages[marks[0] + 1:] if k == "bin"]
            check(all(f["run"] == run for f in old) and new and all(f["run"] == run + 1 for f in new),
                  "restart: old frames before run_started, new frames after")
            check(new and min(f["seq"] for f in new) <= 1, "restart: frameSeq starts again")
        ws2.close()
        ws.close()
    finally:
        srv.kill()


def test_camera_run_ended(exe):
    print("camera stream: run_ended and joining after the end, at --time-scale 20")
    srv = Server(exe, "--time-scale", "20")
    try:
        ws = websocket.create_connection(srv.cam_url(), timeout=10)
        frames = []
        ended = None
        deadline = time.time() + 30
        while time.time() < deadline and ended is None:
            kind, m = recv_cam(ws)
            if kind == "bin":
                frames.append(m)
            elif m["type"] == "run_ended":
                ended = m
        run = frames[0]["run"] if frames else None
        check(ended == {"type": "run_ended", "runId": run}, f"run_ended arrives ({ended})")
        check(collect_cam(ws, 2.5) == [], "run_ended once, then nothing (no frames, no heartbeat)")

        late = websocket.create_connection(srv.cam_url(), timeout=10)
        messages = collect_cam(late, 1.5)
        kinds = [k if k == "bin" else m["type"] for k, m in messages]
        check(kinds == ["hello", "bin", "bin", "run_ended"], f"late joiner: hello, latest frames, run_ended ({kinds})")
        if kinds == ["hello", "bin", "bin", "run_ended"]:
            check(messages[0][1]["runId"] == run and messages[3][1]["runId"] == run, "late joiner: run id")
            for _, f in messages[1:3]:
                last = [g for g in frames if g["link"] == f["link"]][-1]
                check(f == last, f"late joiner: link {f['link']} frame is the last one delivered")
        late.close()
        ws.close()
    finally:
        srv.kill()


def test_video_outage(exe):
    print("camera stream: --video-outage")
    srv = Server(exe, "--video-outage", "ground:1:2", "--video-outage", "vehicle:2:0.5")
    try:
        ws = websocket.create_connection(srv.cam_url(), timeout=10)
        frames = [m for k, m in collect_cam(ws, 5.0) if k == "bin"]
        # Captures every 0.04 s: ground 1.00..2.96 s are frames 25..74, vehicle 2.00..2.48 s are 50..62.
        for link, window in ((1, set(range(25, 75))), (0, set(range(50, 63)))):
            own = [f for f in frames if f["link"] == link]
            missing = missing_seqs(own)
            check(own and own[-1]["seq"] > max(window), f"link {link}: frames resume after the outage")
            check(window <= missing and len(missing - window) <= 3,
                  f"link {link}: the outage window is lost ({len(missing)} missing, {len(window)} in the window)")
        check("Video outage (test hook)" in srv.output(), "the server announces the outage hook")
        ws.close()
    finally:
        srv.kill()
    test_camera_join_during_outage(exe)
    for label, args in (("a bad link name", ["--video-outage", "radio:1:1"]),
                        ("five outages", ["--video-outage", "ground:1:1"] * 5)):
        run = subprocess.run([exe, "--host", "127.0.0.1", "--port", str(free_port()), "--no-archive", *args],
                             capture_output=True, text=True, timeout=10)
        check(run.returncode != 0 and "--video-outage" in run.stderr, f"{label} is rejected")


def test_camera_join_during_outage(exe):
    """The hello of a viewer joining while a link is down says how old that link's replayed frame is."""
    srv = Server(exe, "--video-outage", "vehicle:1:20")
    try:
        ws = websocket.create_connection(srv.cam_url(), timeout=10)
        kind, hello = recv_cam(ws)
        check(kind == "text" and all("lastFrameAge" not in l for l in hello["links"]),
              "no frame to replay yet: no lastFrameAge")
        arrived = {}  # link id -> wall time its latest frame reached the first viewer
        deadline = time.time() + 5.0
        while time.time() < deadline:
            kind, m = recv_cam(ws)
            if kind == "bin":
                arrived[m["link"]] = (time.time(), m)
        late = websocket.create_connection(srv.cam_url(), timeout=10)
        kind, hello = recv_cam(late)
        t_join = time.time()
        replayed = {m["link"]: m for _, m in (recv_cam(late), recv_cam(late))}
        ages = {l["id"]: l.get("lastFrameAge") for l in hello["links"]}
        check(set(replayed) == {0, 1} and all(isinstance(a, (int, float)) and a >= 0 for a in ages.values()),
              f"mid-outage joiner: both frames replayed, each with a lastFrameAge ({ages})")
        if set(replayed) == {0, 1} and all(isinstance(a, (int, float)) for a in ages.values()):
            check(replayed[0]["capture"] < 1.0, f"the dead link replays its last frame ({replayed[0]['capture']:.2f} s)")
            dead = t_join - arrived[0][0]  # the first viewer saw that frame this long ago
            check(ages[0] > 3.0 and abs(ages[0] - dead) < 0.5,
                  f"mid-outage joiner: large age for the dead link ({ages[0]:.2f} s, first viewer saw {dead:.2f} s)")
            check(ages[1] < 0.5, f"mid-outage joiner: small age for the live link ({ages[1]:.3f} s)")
        late.close()
        ws.close()
    finally:
        srv.kill()


def test_stalled_camera_client(exe):
    print("stalled camera client must not disturb healthy camera, truth and telemetry clients")
    # Time scale 4 (200 scene frames/s, one run lasts about 11 s of wall time). The OS socket buffers
    # absorb a stall this short; the next test overflows the queue.
    srv = Server(exe, "--time-scale", "4")
    stalled = None
    try:
        stalled = websocket.create_connection(
            srv.cam_url(), timeout=10, sockopt=[(socket.SOL_SOCKET, socket.SO_RCVBUF, 1024)])
        clients = {"camera": (websocket.create_connection(srv.cam_url(), timeout=10), recv_cam),
                   "truth": (websocket.create_connection(srv.url(), timeout=10), recv),
                   "telemetry": (websocket.create_connection(srv.tlm_url(), timeout=10), recv_tlm)}
        stamps = {name: [] for name in clients}
        scene = []
        truth_frames = []
        for ws, _ in clients.values():
            ws.settimeout(0.002)
        t0 = time.time()
        while time.time() - t0 < 9:  # a run is about 11 s of wall time at this time scale
            for name, (ws, receive) in clients.items():
                for _ in range(20):
                    try:
                        kind, m = receive(ws)
                    except (websocket.WebSocketTimeoutException, socket.timeout):
                        break
                    if kind == "bin":
                        stamps[name].append(time.time())
                        if name == "camera":
                            scene.append(m)
                        elif name == "truth" and not m["flags"] & 4:
                            truth_frames.append(m)

        def worst_gap(values):
            return max(b - a for a, b in zip(values, values[1:]))

        for name in clients:
            check(len(stamps[name]) > 100 and worst_gap(stamps[name]) < 0.5,
                  f"{name}: no stall longer than 0.5 s ({len(stamps[name])} frames, worst "
                  f"{worst_gap(stamps[name]) if len(stamps[name]) > 1 else float('nan'):.3f} s)")
        for link in (0, 1):
            own = [f for f in scene if f["link"] == link]
            rate = len(own) / (stamps["camera"][-1] - stamps["camera"][0])
            check(90 <= rate <= 110, f"healthy camera client: link {link} at ~100 frames/s (got {rate:.1f})")
            check(len(missing_seqs(own)) <= 8, f"healthy camera client: only link losses ({len(missing_seqs(own))})")
        steps = [f["step"] for f in truth_frames]
        check(all(b - a == 10 for a, b in zip(steps, steps[1:])), "healthy truth client lost no frames")
        code, seconds = srv.stop_gracefully()
        check(code == 0 and seconds < 3.5, f"clean shutdown with a stalled camera client (code {code}, {seconds:.2f} s)")
        out = srv.output()
        check("Camera frames dropped (ring full): 0," in out, "no frame was dropped on the sim side")
        print("  server output tail:", " | ".join(out.strip().splitlines()[-3:]))
        for ws, _ in clients.values():
            ws.close()
    finally:
        if stalled is not None:
            stalled.close()
        srv.kill()


def test_camera_queue_overflow(exe):
    print("stalled camera client overflows its own queue only, at --time-scale 20")
    # About 1000 scene frames/s: the loopback socket buffers (a few thousand frames on macOS) fill
    # within seconds, then the per-client queue has to drop. Runs are restarted as they end.
    srv = Server(exe, "--time-scale", "20")
    stalled = None
    try:
        stalled = websocket.create_connection(
            srv.cam_url(), timeout=10, sockopt=[(socket.SOL_SOCKET, socket.SO_RCVBUF, 1024)])
        ws = websocket.create_connection(srv.cam_url(), timeout=10)
        ws.settimeout(0.2)
        runs = {}
        stamps = []
        gaps = []
        t0 = time.time()
        while time.time() - t0 < 9:
            try:
                kind, m = recv_cam(ws)
            except (websocket.WebSocketTimeoutException, socket.timeout):
                continue
            if kind == "bin":
                now = time.time()
                if stamps:
                    gaps.append(now - stamps[-1])
                stamps.append(now)
                runs.setdefault((m["run"], m["link"]), []).append(m)
            elif m["type"] == "run_started":
                stamps = []  # the pause between runs is not a stall
            elif m["type"] == "run_ended":
                truth = websocket.create_connection(srv.url(), timeout=10)
                truth.send(json.dumps({"type": "restart"}))
                truth.close(timeout=0.1)
        total = sum(len(frames) for frames in runs.values())
        check(total > 5000 and gaps and max(gaps) < 0.5,
              f"healthy camera client keeps receiving ({total} frames, worst gap {max(gaps or [0]):.3f} s)")
        worst = max(len(missing_seqs(frames)) for frames in runs.values())
        check(worst <= 12, f"healthy camera client: only link losses (worst {worst} per run and link)")
        code, seconds = srv.stop_gracefully()
        check(code == 0 and seconds < 3.5, f"clean shutdown (code {code}, {seconds:.2f} s)")
        out = srv.output()
        dropped = [int(line.rsplit(" ", 1)[1]) for line in out.splitlines()
                   if line.startswith("Camera frames dropped")]
        check(dropped and dropped[0] > 0, f"the stalled client's queue overflowed (drops {dropped})")
        check("Camera frames dropped (ring full): 0," in out, "no frame was dropped on the sim side")
        ws.close(timeout=0.1)
    finally:
        if stalled is not None:
            stalled.close()
        srv.kill()


def test_client_cap(exe):
    print(f"WebSocket client cap ({WS_CLIENT_CAP} over all endpoints)")
    srv = Server(exe)
    clients = []

    def try_connect(url):
        try:
            return websocket.create_connection(url, timeout=5)
        except (websocket.WebSocketException, OSError):
            return None

    try:
        urls = [srv.url(), srv.tlm_url(), srv.cam_url()]
        for i in range(WS_CLIENT_CAP):
            ws = try_connect(urls[i % 3])
            if ws is None:
                break
            clients.append(ws)
        check(len(clients) == WS_CLIENT_CAP, f"{WS_CLIENT_CAP} WebSockets accepted ({len(clients)})")
        extra = [try_connect(u) for u in urls]
        check(all(ws is None for ws in extra), "one more is refused on every endpoint")
        clients.extend(ws for ws in extra if ws is not None)
        t0 = time.time()
        status, _, _ = http_get(srv.port, "/gnc/")
        check(status == 200 and time.time() - t0 < 2.0, f"plain HTTP stays reachable at the cap ({status})")
    finally:
        for ws in clients:
            ws.close(timeout=0.1)
        srv.kill()


def main():
    exe = sys.argv[1] if len(sys.argv) > 1 else default_server_path()
    print("server:", exe)
    test_basic_and_restart(exe)
    test_halted_and_heartbeat(exe)
    test_stalled_client_and_shutdown(exe)
    test_telemetry_stream(exe)
    test_stalled_telemetry_client(exe)
    test_ground_service(exe)
    test_camera_stream(exe)
    test_camera_run_ended(exe)
    test_video_outage(exe)
    test_stalled_camera_client(exe)
    test_camera_queue_overflow(exe)
    test_client_cap(exe)
    print()
    if failures:
        print(f"{len(failures)} check(s) FAILED")
        return 1
    print("all checks passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
