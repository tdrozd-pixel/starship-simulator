"""Camera viewer (/cameras/) checks for run_web_tests.py. The camera stream is mocked with
route_web_socket and Python-packed frames (docs/protocol/camera_stream.md), so no server is needed.

Feed freshness is tested on Playwright's fake page clock (performance.now, timers and animation
frames): feed ages move only when a test advances it, so the results do not depend on how fast the
machine draws (software GL needs most of a second per tile). Pixels come from the real renderer; the
timing checks use four of the nine cameras to keep the run short.

The mock time scale is 0.5, which makes the feed thresholds 0.4 s (FROZEN) and 4 s (NO SIGNAL)."""
import json
import os
import re
import struct
import tempfile
import time
import traceback

SHOTS = os.environ.get("CAMERA_SHOT_DIR", tempfile.gettempdir())
TIME_SCALE = 0.5
VIEWPORT = {"width": 960, "height": 600}
SLOW_MS = 180000  # software GL compiles for 10 s or more on an idle machine, far longer on a busy one

IDS = ["engine_bay_a", "engine_bay_b", "aft_down", "pin_left", "pin_right", "pad_wide", "tower_top", "tower_arm", "tracker"]
PRESETS = [["prop"], ["prop"], ["prop", "gnc"], ["gnc", "struct"], ["gnc", "struct"],
           ["flight", "gnc", "prop", "struct"], ["gnc", "flight"], ["struct", "flight"], ["flight"]]
BY_PRESET = {p: [i for i, ps in zip(IDS, PRESETS) if p in ps] for p in ("flight", "prop", "gnc", "struct")}
FOUR = ["engine_bay_a", "aft_down", "pad_wide", "tracker"]  # catalog indices stay as in the full set
VEHICLE_LINK = FOUR[:2]
GROUND_LINK = FOUR[2:]

# Values that must never show up as text or through the test hooks.
THROTTLE = 0.8125
POSITION_NORTH = -7.265625

TOWER = {"position": [60, 0], "approachDir": [-1, 0], "mastHalfWidth": 6, "mastHeight": 145, "hingeHalfSpacing": 8,
         "hingeSetback": 6, "armLength": 16, "armHalfWidth": 1, "armThickness": 1.5, "railHeight": 75,
         "armOpenAngle": 0.349066, "armClosedAngle": 0.0834301, "pinHeight": 31, "pinOffset": 7}


def catalog():
    cameras = []
    for index, (cid, presets) in enumerate(zip(IDS, PRESETS)):
        body = index < 5
        cameras.append({"index": index, "id": cid, "name": cid.replace("_", " ").capitalize(), "link": 0 if body else 1,
                        "mount": "body" if body else "world",
                        "position": [-9.0 - index, 6.0, 4.0] if body else [-90.0 - 5 * index, -120.0, 40.0],
                        "target": [0.0, 0.0, 12.0] if body else [0.0, 0.0, 40.0], "up": [0, 0, 1], "vfovDeg": 60,
                        "near": 0.5, "far": 8000, "width": 960, "height": 540, "track": False, "presets": presets})
    return cameras


def hello(run=3, protocol=1, only=None, ages=None):
    """ages: {link id: lastFrameAge [s, wall]} for the links whose latest frame is replayed after this hello."""
    links = [{"id": 0, "name": "vehicle", "frozenAfter": 0.2, "noSignalAfter": 2.0},
             {"id": 1, "name": "ground", "frozenAfter": 0.2, "noSignalAfter": 2.0}]
    for link in links:
        if ages and link["id"] in ages:
            link["lastFrameAge"] = ages[link["id"]]
    return {"type": "hello", "stream": "camera", "protocol": protocol, "runId": run, "timeScale": TIME_SCALE,
            "frameRateHz": 25, "links": links,
            "cameras": [c for c in catalog() if only is None or c["id"] in only], "vehicle": {"name": "test ship", "length": 52.0, "radius": 4.5}, "tower": TOWER}


def scene_frame(run, link, seq, height=20.0, ok_mask=0x1FF, version=1):
    capture = seq * 0.04
    data = struct.pack("<4sHHIBBBBIIdd3d4f6f3f3f2f4f8x", b"SCAM", version, 1, run, link, 0b000111, 0, 0, seq, ok_mask,
                       capture, capture + 0.08, 3.5, POSITION_NORTH, height, 1.0, 0.0, 0.0, 0.0,
                       THROTTLE, THROTTLE, THROTTLE, 0.0, 0.0, 0.0, 0.01, 0.02, 0.03, -0.01, -0.02, -0.03, 0.2, 0.2,
                       0.6, 0.6, 0.1, 0.1)
    assert len(data) == 160, len(data)
    return data


# Hash and share of lit pixels of one tile of the shared canvas (needs preserveDrawingBuffer).
TILE_PIXELS = """(id) => {
  const tile = window.__cameraViewer.tiles().find((t) => t.id === id);
  const ratio = window.__cameraViewer.stats().pictures.pixelRatio;
  const r = tile.rect;
  const c = document.createElement('canvas');
  c.width = Math.floor(r.width * ratio) - 2; c.height = Math.floor(r.height * ratio) - 2;
  const g = c.getContext('2d', { willReadFrequently: true });
  g.drawImage(document.getElementById('view'), r.x * ratio + 1, r.y * ratio + 1, c.width, c.height, 0, 0, c.width, c.height);
  const d = g.getImageData(0, 0, c.width, c.height).data;
  let h = 2166136261, lit = 0;
  for (let i = 0; i < d.length; i += 4) {
    h = Math.imul(h ^ (d[i] | (d[i + 1] << 8) | (d[i + 2] << 16)), 16777619) >>> 0;
    if (d[i] + d[i + 1] + d[i + 2] > 24) lit++;
  }
  return { hash: h, lit: lit / (d.length / 4) };
}"""


class Feed:
    """The mocked server side of one page: remembers its sockets and sends frames."""

    def __init__(self, page, on_connect=None, only=None):
        self.page = page
        self.sockets = []
        self.sent_by_client = []
        self.run = 3
        self.seq = {0: -1, 1: -1}
        self.on_connect = on_connect
        self.only = only
        self.urls = []  # every WebSocket the page opens (routed sockets raise no page "websocket" event)
        page.route_web_socket(re.compile(".*"), self._route)

    def _route(self, ws):
        self.urls.append(ws.url)
        if ws.url.endswith("/ws/camera"):
            self._connect(ws)
        else:
            ws.close()

    def _connect(self, ws):
        self.sockets.append(ws)
        ws.on_message(lambda m: self.sent_by_client.append(m))
        if self.on_connect:
            self.on_connect(ws)
        else:
            ws.send(json.dumps(hello(self.run, only=self.only)))

    def json(self, message):
        self.sockets[-1].send(json.dumps(message))

    def raw(self, data):
        """Sends one binary frame and returns once the page's feed has taken or rejected it."""
        count = "Object.values((({acceptedByLink, accepted, ...r}) => r)(window.__cameraViewer.stats().feed))" \
                ".reduce((a, b) => a + b, window.__cameraViewer.stats().feed.accepted)"
        before = self.page.evaluate(count)
        self.sockets[-1].send(data)
        until(self.page, lambda: self.page.evaluate(count) > before, "a frame to arrive", advance=0)

    def frame(self, link, step=1, run=None, **kwargs):
        self.seq[link] += step
        self.raw(scene_frame(self.run if run is None else run, link, self.seq[link], **kwargs))

    def tick(self, links=(0, 1), ms=40, **kwargs):
        """One frame on each link, then `ms` of page time."""
        for link in links:
            self.frame(link, **kwargs)
        self.page.clock.run_for(ms)


def until(page, condition, what, advance=20, timeout=SLOW_MS / 1000):
    """Waits (real time) for condition(), advancing the fake page clock by `advance` ms per try."""
    deadline = time.time() + timeout
    while not condition():
        if time.time() > deadline:
            raise AssertionError("timed out waiting for " + what)
        page.wait_for_timeout(20)
        if advance:
            page.clock.run_for(advance)


def open_paused(page, url):
    """Loads the viewer with the fake clock installed, then stops it once the pictures can be drawn."""
    page.clock.install()
    page.goto(url)
    wait_ready(page)
    page.clock.pause_at(page.evaluate("Date.now()") + 500)
    page.clock.run_for(100)


def statuses(page):
    return {t["id"]: t["status"] for t in page.evaluate("window.__cameraViewer.tiles()")}


def stats(page):
    return page.evaluate("window.__cameraViewer.stats()")


def new_page(browser, errors, **kwargs):
    context = browser.new_context(viewport=VIEWPORT, **kwargs)
    page = context.new_page()
    page.on("pageerror", lambda e: errors.append("pageerror: " + str(e)))
    # Missing ground imagery (web/data/ground is not in git) is a handled 404.
    page.on("console", lambda m: errors.append("console: " + m.text)
            if m.type == "error" and "Failed to load resource" not in m.text else None)
    return context, page


def wait_ready(page):
    page.wait_for_function("window.__cameraViewer && window.__cameraViewer.stats().pictures"
                           " && window.__cameraViewer.stats().pictures.ready"
                           " && window.__cameraViewer.tiles().length > 0", timeout=SLOW_MS)


def wait_status(page, wanted, timeout=SLOW_MS):
    """Waits until every camera in `wanted` {id: status} shows its status."""
    try:
        page.wait_for_function(
            "(w) => { const t = window.__cameraViewer.tiles(); return Object.entries(w).every(([id, s]) =>"
            " t.some((x) => x.id === id && x.status === s)); }", arg=wanted, timeout=timeout)
    except Exception as e:
        raise AssertionError(f"wanted {wanted}, got {statuses(page)}, {stats(page)}") from e


def feed_checks(browser, base, fails):
    def check(cond, what):
        if not cond:
            fails.append("cameras feed: " + what)

    errors, requests = [], []
    context, page = new_page(browser, errors)
    page.on("request", lambda r: requests.append(r.url))
    feed = Feed(page, only=FOUR)
    open_paused(page, base + "/cameras/?quality=low")
    clock = page.clock

    def pixels(cid):
        return page.evaluate(TILE_PIXELS, cid)

    def expect(wanted, what):
        got = statuses(page)
        check(all(got.get(i) == s for i, s in wanted.items()), f"{what}: {got}")

    def every(status):
        return {i: status for i in FOUR}

    expect(every("NO SIGNAL"), "before the first frame")
    check(pixels("pad_wide")["lit"] == 0, "no frame yet: the tile shows no picture")

    # LIVE on both links.
    for k in range(4):
        feed.tick(height=18.0 + k)
    expect(every("LIVE"), "frames arriving")
    check(pixels("pad_wide")["lit"] > 0.5, "a live tile shows a picture")
    tile = page.locator('button.tile[data-camera="pad_wide"]')
    clock.run_for(120)  # the tile text refreshes at 10 Hz
    check(tile.locator(".t-name").inner_text() == "Pad wide", "tile name")
    check(tile.locator(".t-time").inner_text() == "T+00:00.1", "tile mission time " + tile.locator(".t-time").inner_text())
    check(re.fullmatch(r"age \d+\.\d s", tile.locator(".t-age").inner_text()) is not None, "tile age")
    page.screenshot(path=os.path.join(SHOTS, "cameras_live_mock.png"))

    # The vehicle link stops: LIVE just under the threshold, FROZEN just over it.
    feed.tick(height=24.0, ms=20)
    clock.run_for(340)
    expect(every("LIVE"), "0.36 s after the last frame")
    clock.run_for(80)
    expect(every("FROZEN"), "0.44 s after the last frame")
    frozen = {i: pixels(i) for i in VEHICLE_LINK}
    moving = pixels("pad_wide")["hash"]
    draws = stats(page)["pictures"]["drawsByCamera"]
    time_text = page.locator('button.tile[data-camera="aft_down"] .t-time').inner_text()
    for k in range(3):
        feed.tick(links=(1,), height=70.0 + 3 * k)
    expect({**{i: "FROZEN" for i in VEHICLE_LINK}, **{i: "LIVE" for i in GROUND_LINK}}, "vehicle link silent")
    after = stats(page)["pictures"]["drawsByCamera"]
    check(all(after[i] == draws[i] + 3 for i in GROUND_LINK), f"ground tiles are drawn once per frame {draws} {after}")
    check(all(after[i] == draws[i] for i in VEHICLE_LINK), "frozen tiles are not redrawn")
    check(pixels("pad_wide")["hash"] != moving, "the ground picture changes")
    check(all(pixels(i) == frozen[i] for i in VEHICLE_LINK), "frozen pictures are pixel identical")
    check(all(v["lit"] > 0.2 for v in frozen.values()), "frozen tiles hold a picture")
    check(page.locator('button.tile[data-camera="aft_down"] .t-time').inner_text() == time_text, "frozen mission time holds")

    # A forced redraw of a frozen picture (enlarge and back: same size again) gives the same pixels.
    full = stats(page)["pictures"]["fullRedraws"]
    page.locator('button.tile[data-camera="aft_down"]').click()
    clock.run_for(40)
    page.keyboard.press("Escape")
    clock.run_for(40)
    check(stats(page)["pictures"]["fullRedraws"] >= full + 2, "the views were redrawn")
    again = {i: pixels(i) for i in VEHICLE_LINK}
    check(again == frozen, f"redrawn frozen pictures are pixel identical ({again} {frozen})")
    page.screenshot(path=os.path.join(SHOTS, "cameras_frozen_mock.png"))

    # Blackout: no picture from 4 s without a frame.
    for _ in range(12):
        feed.tick(links=(1,), ms=320)
    expect({**{i: "NO SIGNAL" for i in VEHICLE_LINK}, **{i: "LIVE" for i in GROUND_LINK}}, "after 4 s")
    check(all(pixels(i)["lit"] == 0 for i in VEHICLE_LINK), "NO SIGNAL shows no picture")
    check(page.locator('button.tile[data-camera="aft_down"] .t-time').inner_text() == "T --", "no time without a picture")
    page.screenshot(path=os.path.join(SHOTS, "cameras_nosignal_mock.png"))

    # Recovery after lost frames.
    feed.seq[0] += 60
    feed.tick()
    expect(every("LIVE"), "recovery")
    check(pixels("aft_down")["lit"] > 0.2, "recovery shows a picture")

    # A camera whose ok bit is clear.
    feed.tick(ok_mask=0x1FF & ~(1 << 2))
    expect({"aft_down": "NO SIGNAL", "engine_bay_a": "LIVE", "pad_wide": "LIVE"}, "ok mask")
    check(pixels("aft_down")["lit"] == 0 and pixels("engine_bay_a")["lit"] > 0.2, "a failed camera shows no picture")
    feed.tick()

    # Old and foreign runs and repeated frames are dropped.
    before = stats(page)["feed"]
    feed.raw(scene_frame(2, 0, 5000))
    feed.raw(scene_frame(4, 1, 5000))
    feed.raw(scene_frame(3, 0, feed.seq[0]))
    feed.raw(scene_frame(3, 0, 1))
    s = stats(page)["feed"]
    check(s["otherRun"] == before["otherRun"] + 2 and s["stale"] == before["stale"] + 2
          and s["accepted"] == before["accepted"], f"rejects {before} {s}")

    # A hidden tab draws nothing while the feed state keeps updating.
    page.evaluate("""() => { Object.defineProperty(document, 'hidden', { configurable: true, get: () => true });
                     document.dispatchEvent(new Event('visibilitychange')); }""")
    s0 = stats(page)
    for k in range(5):
        feed.tick(height=30.0 + k)
    s1 = stats(page)
    check(s1["pictures"]["tileDraws"] == s0["pictures"]["tileDraws"], "hidden tab: nothing is drawn")
    check(s1["feed"]["accepted"] == s0["feed"]["accepted"] + 10, "hidden tab: frames are still taken")
    page.evaluate("() => { delete document.hidden; document.dispatchEvent(new Event('visibilitychange')); }")
    clock.run_for(40)
    check(stats(page)["pictures"]["tileDraws"] == s1["pictures"]["tileDraws"] + 4, "visible again: the newest pictures only")

    # run_ended of another run is ignored.
    feed.tick()
    feed.json({"type": "run_ended", "runId": 2})
    page.wait_for_timeout(200)
    clock.run_for(40)
    expect(every("LIVE"), "run_ended of an old run is ignored")

    # A new run clears every picture.
    feed.run = 4
    feed.seq = {0: -1, 1: -1}
    feed.json({"type": "run_started", "runId": 4})
    until(page, lambda: set(statuses(page).values()) == {"NO SIGNAL"}, "the new run to clear the pictures")
    clock.run_for(40)
    check(all(pixels(i)["lit"] == 0 for i in ("aft_down", "pad_wide")), "new run: no old picture")
    for _ in range(2):
        feed.tick()
    expect(every("LIVE"), "new run frames from frameSeq 0")

    # Run ended: the last picture is held past every age threshold.
    held = pixels("pad_wide")
    feed.json({"type": "run_ended", "runId": 4})
    until(page, lambda: set(statuses(page).values()) == {"RUN ENDED"}, "RUN ENDED")
    clock.run_for(9000)
    expect(every("RUN ENDED"), "run ended holds")
    check(pixels("pad_wide") == held and held["lit"] > 0.5, "run ended: the last picture holds")

    # Nothing from a frame but its time, age and status is shown or exposed.
    text = page.evaluate("document.body.innerText")
    hooks = page.evaluate("JSON.stringify([window.__cameraViewer.stats(), window.__cameraViewer.tiles()])")
    for value in (str(THROTTLE), str(POSITION_NORTH), "7.265"):
        check(value not in text and value not in hooks, "a frame value leaks: " + value)
    for key in ("quat", "engineThrottle", "gimbal", "armAngle", "flapAngle", '"pos"', "captureTime"):
        check(key not in hooks, "the test hooks expose " + key)
    for line in page.locator("button.tile").all_inner_texts():
        extra = [w for w in line.split("\n") if w.strip() and not re.fullmatch(
            r"[A-Z][a-z]+( [a-z]+)*( [AB])?|LIVE|FROZEN|NO SIGNAL|RUN ENDED|T --|T[+-]\d\d:\d\d\.\d|age (>?\d+(\.\d)? s|--)",
            w.strip())]
        check(not extra, f"unexpected tile text {extra}")

    # Reconnect: the held pictures stay while down; the new hello clears them.
    count = len(feed.sockets)
    feed.run = 9
    feed.sockets[-1].close()
    until(page, lambda: stats(page)["connection"] != "open", "the connection to drop", advance=0)
    expect(every("RUN ENDED"), "a lost connection after the run end keeps the held pictures")
    until(page, lambda: len(feed.sockets) > count and stats(page)["connection"] == "open", "the reconnect", advance=100)
    until(page, lambda: set(statuses(page).values()) == {"NO SIGNAL"}, "the new hello to clear the pictures")
    feed.seq = {0: -1, 1: -1}
    feed.tick()
    expect(every("LIVE"), "live after the reconnect")
    count = len(feed.sockets)
    feed.on_connect = lambda ws: ws.close()  # the server stays away: mid-run the picture freezes, then goes
    feed.sockets[-1].close()
    until(page, lambda: stats(page)["connection"] != "open", "the connection to drop", advance=0)
    clock.run_for(500)
    expect(every("FROZEN"), "mid-run disconnect")
    clock.run_for(4000)
    expect(every("NO SIGNAL"), "long disconnect")

    check(len(feed.urls) >= 3 and all(u.endswith("/ws/camera") for u in feed.urls), f"only /ws/camera: {feed.urls}")
    bad = [u for u in requests if any(s in u for s in ("/ws/truth", "/ws/telemetry", "/api/", "/js/gnc/", "/js/console/",
                                                       "truthClient"))]
    check(not bad, f"requests the viewer must not make: {bad}")
    check(not feed.sent_by_client, f"the viewer sends nothing: {feed.sent_by_client}")
    fails.extend("cameras feed: " + e for e in errors)
    context.close()
    print("cameras feed: live, frozen, blackout, ok mask, run change, run end, reconnect, isolation checked")


def join_age_checks(browser, base, fails):
    """A viewer that joins or reconnects shows each replayed frame at the age the hello gives it."""
    def check(cond, what):
        if not cond:
            fails.append("cameras join age: " + what)

    errors = []
    context, page = new_page(browser, errors)
    ages = [{0: 9.0, 1: 0.05}]  # the vehicle link has been dead for 9 s
    feed = Feed(page, only=FOUR)
    feed.on_connect = lambda ws: ws.send(json.dumps(hello(feed.run, only=FOUR, ages=ages[0])))
    open_paused(page, base + "/cameras/?quality=low")

    def text(cid, cls):
        return page.locator(f'button.tile[data-camera="{cid}"] {cls}').inner_text()

    def lit(cid):
        return page.evaluate(TILE_PIXELS, cid)["lit"]

    def expect(vehicle, ground, what):
        wanted = {**{i: vehicle for i in VEHICLE_LINK}, **{i: ground for i in GROUND_LINK}}
        check(statuses(page) == wanted, f"{what}: {statuses(page)}")

    feed.tick(ms=40)  # the two replayed frames
    expect("NO SIGNAL", "LIVE", "joining with a link dead for 9 s")
    check(lit("aft_down") == 0 and lit("pad_wide") > 0.5, "dead link: no picture; live link: picture")
    check(text("aft_down", ".t-age") == "age 9.0 s", "dead link age " + text("aft_down", ".t-age"))
    check(text("aft_down", ".t-time") == "T --", "dead link shows no time")
    page.screenshot(path=os.path.join(SHOTS, "cameras_join_dead_link_mock.png"))
    feed.tick()  # live frames: nothing of the replay age is left
    page.clock.run_for(80)
    expect("LIVE", "LIVE", "the link comes back")
    check(text("aft_down", ".t-age") == "age 0.1 s" or text("aft_down", ".t-age") == "age 0.0 s",
          "live frame age " + text("aft_down", ".t-age"))

    # Reconnect to a link that has been down for 1 s: past FROZEN (0.4 s), short of NO SIGNAL (4 s).
    ages[0] = {0: 1.0, 1: 0.02}
    count = len(feed.sockets)
    feed.sockets[-1].close()
    until(page, lambda: len(feed.sockets) > count and stats(page)["connection"] == "open", "the reconnect", advance=100)
    until(page, lambda: set(statuses(page).values()) == {"NO SIGNAL"}, "the new hello to clear the pictures")
    feed.tick(ms=120)
    expect("FROZEN", "LIVE", "reconnecting to a link down for 1 s")
    check(lit("aft_down") > 0.2, "a frozen replay holds its picture")
    check(text("aft_down", ".t-age") in ("age 1.0 s", "age 1.1 s"), "frozen replay age " + text("aft_down", ".t-age"))
    fails.extend("cameras join age: " + e for e in errors)
    context.close()

    # A value that is not a finite, non-negative number makes the hello unusable.
    context, page = new_page(browser, [])
    feed = Feed(page, lambda ws: ws.send(json.dumps(hello(ages={0: -1.0}))))
    page.goto(base + "/cameras/?quality=low")
    page.wait_for_selector("#alert:visible", timeout=30000)
    check("lastFrameAge" in page.inner_text("#alert"), "bad lastFrameAge message: " + page.inner_text("#alert"))
    context.close()
    print("cameras join age: join and reconnect during a dead link, bad value checked")


def loading_checks(browser, base, fails):
    """While the assets load no tile claims to be LIVE, and a link's trouble still shows."""
    def check(cond, what):
        if not cond:
            fails.append("cameras loading: " + what)

    errors, held = [], []
    context, page = new_page(browser, errors)
    page.route("**/assets/models/ship.glb", lambda route: held.append(route))  # answered only when the test says so
    feed = Feed(page, only=FOUR)
    page.clock.install()
    page.goto(base + "/cameras/?quality=low")
    page.wait_for_function("window.__cameraViewer && window.__cameraViewer.tiles().length > 0", timeout=SLOW_MS)
    # pause_at takes seconds. It must move the clock only a little: the 15 s asset timeout is on this clock.
    page.clock.pause_at((page.evaluate("Date.now()") + 500) / 1000)
    page.clock.run_for(100)

    def expect(vehicle, ground, what):
        wanted = {**{i: vehicle for i in VEHICLE_LINK}, **{i: ground for i in GROUND_LINK}}
        got = statuses(page)
        shown = {i: page.locator(f'button.tile[data-camera="{i}"] .t-status').inner_text() for i in FOUR}
        check(got == wanted and shown == wanted, f"{what}: {got} {shown}")

    expect("NO SIGNAL", "NO SIGNAL", "loading, no frame yet")
    for _ in range(3):
        feed.tick()
    check(not stats(page)["pictures"]["ready"] and len(held) == 1, "the assets are still loading")
    expect("LOADING", "LOADING", "frames arriving while loading")
    check(stats(page)["pictures"]["tileDraws"] == 0, "nothing is drawn while loading")
    check(page.is_visible("#empty") and "Loading" in page.inner_text("#empty"), "loading message")
    page.screenshot(path=os.path.join(SHOTS, "cameras_loading_mock.png"))
    for _ in range(2):
        feed.tick(links=(1,), ms=320)
    expect("FROZEN", "LOADING", "a frozen link shows while loading")
    for _ in range(12):
        feed.tick(links=(1,), ms=320)
    expect("NO SIGNAL", "LOADING", "a dead link shows while loading")

    held[0].continue_()
    until(page, lambda: stats(page)["pictures"]["ready"], "the assets", advance=0)
    feed.tick()
    expect("LIVE", "LIVE", "assets loaded")
    check(page.evaluate(TILE_PIXELS, "pad_wide")["lit"] > 0.5, "LIVE with a picture")
    fails.extend("cameras loading: " + e for e in errors)
    context.close()

    # Embedded panel with a model that fails: the label and the warning stay visible and inside the frame.
    errors = []
    context, page = new_page(browser, errors)
    page.set_viewport_size({"width": 420, "height": 360})
    page.route("**/assets/models/ship.glb", lambda route: route.abort())
    Feed(page, only=FOUR)
    page.goto(base + "/cameras/?embed=1&quality=low")
    wait_ready(page)
    check(page.is_visible("#notes") and "Ship model not loaded" in page.inner_text("#notes"),
          "embed shows the warning: " + page.evaluate("document.getElementById('notes').textContent"))
    check(page.is_visible("footer .sim-label-compact"), "embed label with a warning")
    inside = page.evaluate("""() => ['notes', 'stage'].every((id) => { const r = document.getElementById(id).getBoundingClientRect();
        return r.width > 0 && r.height > 0 && r.left >= 0 && r.right <= innerWidth && r.bottom <= innerHeight; })""")
    check(inside, "warning and stage are inside the frame")
    page.screenshot(path=os.path.join(SHOTS, "cameras_embed_warning_mock.png"))
    fails.extend("cameras loading: " + e for e in errors)
    context.close()
    print("cameras loading: LOADING state, link status during loading, embed label and warnings checked")


def view_checks(browser, base, fails):
    def check(cond, what):
        if not cond:
            fails.append("cameras views: " + what)

    errors = []
    context, page = new_page(browser, errors)
    feed = Feed(page)
    page.goto(base + "/cameras/?preset=prop&quality=low")
    wait_ready(page)

    def shown():
        return [t["id"] for t in page.evaluate("window.__cameraViewer.tiles()")]

    def query():
        return page.evaluate("location.search")

    def settle():
        page.wait_for_timeout(100)
        page.evaluate("() => new Promise((done) => requestAnimationFrame(() => requestAnimationFrame(() => done())))")

    check(shown() == BY_PRESET["prop"], f"?preset=prop {shown()}")
    check(page.is_visible("footer .sim-label") and not page.is_visible("footer .sim-label-compact"), "full label")
    check(page.get_attribute('#presets [data-preset="prop"]', "aria-pressed") == "true", "preset button state")
    check(page.locator("button.tile:visible").count() == len(BY_PRESET["prop"]), "hidden tiles are hidden")
    for preset in ("gnc", "struct", "flight", "all"):
        page.click(f'#presets [data-preset="{preset}"]')
        settle()
        check(shown() == (IDS if preset == "all" else BY_PRESET[preset]), f"preset {preset}: {shown()}")
        check(("preset=" + preset in query()) == (preset != "all"), f"URL for {preset}: {query()}")

    # Keyboard: focus a tile, Enter enlarges it, Escape goes back and returns the focus.
    page.click('#presets [data-preset="gnc"]')
    settle()
    page.focus('button.tile[data-camera="pin_left"]')
    page.keyboard.press("Enter")
    settle()
    check(shown() == ["pin_left"] and "camera=pin_left" in query() and "preset=gnc" in query(), f"enlarge {shown()} {query()}")
    check(page.is_visible("#back"), "back button in the single view")
    big = page.evaluate("window.__cameraViewer.tiles()[0].rect")
    check(big["width"] > 700, f"the single view fills the stage {big}")
    page.keyboard.press("Escape")
    settle()
    check(shown() == BY_PRESET["gnc"] and "camera=" not in query() and not page.is_visible("#back"), f"escape {shown()} {query()}")
    check(page.evaluate("document.activeElement.dataset.camera") == "pin_left", "focus returns to the tile")
    # Tab reaches the tiles in catalog order.
    page.keyboard.press("Tab")
    check(page.evaluate("document.activeElement.dataset.camera") == "pin_right", "tab order")
    page.keyboard.press("Space")
    settle()
    check(shown() == ["pin_right"], f"space enlarges {shown()}")
    page.go_back()
    settle()
    check(shown() == BY_PRESET["gnc"], f"browser back returns to the grid {shown()} {query()}")
    page.click('button.tile[data-camera="aft_down"]')
    settle()
    page.click("#back")
    settle()
    check(shown() == BY_PRESET["gnc"], "back button")

    # The URL restores a single view; an unknown camera or preset falls back.
    page.goto(base + "/cameras/?camera=tower_arm&quality=low")
    wait_ready(page)
    settle()
    check(shown() == ["tower_arm"], f"?camera= {shown()}")
    page.goto(base + "/cameras/?camera=nope&preset=booster&quality=low")
    wait_ready(page)
    settle()
    check(shown() == IDS and "camera=" not in query(), f"unknown values {shown()} {query()}")

    # Embedded: compact chrome, and no history entries (a console owns the browser history).
    page.goto(base + "/cameras/?preset=struct&embed=1&quality=low")
    wait_ready(page)
    settle()
    check(shown() == BY_PRESET["struct"], "embed preset")
    check(not page.is_visible(".pos") and not page.is_visible("#quality"), "compact chrome")
    check(page.is_visible("footer .sim-label-compact") and not page.is_visible("footer .sim-label"),
          "embed: the compact label replaces the long one")
    label = page.inner_text("footer")
    check("SIMULATED CAMERAS" in label and "estimates" in label, f"embed keeps the simulated, estimates label: {label}")
    length = page.evaluate("history.length")
    page.click('button.tile[data-camera="tower_arm"]')
    settle()
    page.click('#presets [data-preset="prop"]')
    settle()
    check(page.evaluate("history.length") == length and "embed=1" in query(), "embed adds no history entries")
    page.set_viewport_size({"width": 420, "height": 300})
    fits = ("() => window.__cameraViewer.tiles().every((t) => t.rect.x >= 0 && t.rect.y >= 0"
            " && t.rect.x + t.rect.width <= 420 && t.rect.y + t.rect.height <= 300)")
    try:
        page.wait_for_function(fits, timeout=SLOW_MS)
    except Exception:  # noqa: BLE001
        check(False, f"fits a small frame {page.evaluate('window.__cameraViewer.tiles()')}")
    page.screenshot(path=os.path.join(SHOTS, "cameras_embed_mock.png"))
    check(feed.urls and all(u.endswith("/ws/camera") for u in feed.urls), f"only /ws/camera: {feed.urls}")
    fails.extend("cameras views: " + e for e in errors)
    context.close()
    print("cameras views: presets, enlarge by keyboard and mouse, back, URL, embed checked")


def failure_checks(browser, base, fails):
    def check(cond, what):
        if not cond:
            fails.append("cameras failures: " + what)

    # A client that joins after the run ended holds the last pictures.
    errors = []
    context, page = new_page(browser, errors)

    def ended_join(ws):
        ws.send(json.dumps(hello(5)))
        ws.send(scene_frame(5, 0, 900))
        ws.send(scene_frame(5, 1, 905))
        ws.send(json.dumps({"type": "run_ended", "runId": 5}))

    Feed(page, ended_join)
    page.goto(base + "/cameras/?quality=low&preset=flight")
    wait_ready(page)
    wait_status(page, {i: "RUN ENDED" for i in BY_PRESET["flight"]})
    page.wait_for_function("window.__cameraViewer.stats().pictures.tileDraws >= 4", timeout=SLOW_MS)
    check(page.evaluate(TILE_PIXELS, "pad_wide")["lit"] > 0.5, "late join: picture")
    fails.extend("cameras failures: " + e for e in errors)
    context.close()

    # Version mismatches (hello or frame): a visible error, no pictures and no reconnect loop.
    for name, on_connect in (("hello", lambda ws: ws.send(json.dumps(hello(protocol=2)))),
                             ("frame", lambda ws: (ws.send(json.dumps(hello())), ws.send(scene_frame(3, 0, 1)),
                                                   ws.send(scene_frame(3, 0, 2, version=2))))):
        context, page = new_page(browser, [])
        feed = Feed(page, on_connect)
        page.goto(base + "/cameras/?quality=low")
        page.wait_for_selector("#alert:visible", timeout=30000)
        page.wait_for_timeout(2500)
        text = page.inner_text("#alert")
        check("version" in text and "Not reconnecting" in text, f"{name} version mismatch message: {text}")
        check(len(feed.sockets) == 1, f"{name} version mismatch reconnected {len(feed.sockets)} times")
        check(page.inner_text("#conn") == "STREAM ERROR", f"{name}: connection badge")
        check(all(t["status"] == "NO SIGNAL" and not t["hasPicture"]
                  for t in page.evaluate("window.__cameraViewer.tiles()")), f"{name}: no pictures")
        context.close()

    # No WebGL2: say so; the feed status still works.
    # No float render targets: say so and draw without the sensor pass.
    for name, script, expected in (
            ("no webgl2", """const get = HTMLCanvasElement.prototype.getContext;
                HTMLCanvasElement.prototype.getContext = function (type, ...rest) {
                  return type === 'webgl2' ? null : get.call(this, type, ...rest); };""", "NO PICTURES"),
            ("no float targets", """const ext = WebGL2RenderingContext.prototype.getExtension;
                WebGL2RenderingContext.prototype.getExtension = function (n) {
                  return /^EXT_color_buffer_(half_)?float$/.test(n) ? null : ext.call(this, n); };""", "REDUCED PICTURE")):
        errors = []
        context, page = new_page(browser, errors)
        page.add_init_script(script)
        feed = Feed(page, only=FOUR)
        if name == "no float targets":
            open_paused(page, base + "/cameras/?quality=low")
        else:
            page.clock.install()
            page.goto(base + "/cameras/?quality=low")
            page.wait_for_function("window.__cameraViewer && window.__cameraViewer.stats().connection === 'open'"
                                   " && window.__cameraViewer.tiles().length > 0", timeout=30000)
            page.clock.pause_at(page.evaluate("Date.now()") + 500)
        check(page.is_visible("#alert") and expected in page.inner_text("#alert"),
              f"{name}: {page.inner_text('#alert')}")
        feed.tick()
        check(statuses(page) == {i: "LIVE" for i in FOUR}, f"{name}: feed status works {statuses(page)}")
        if name == "no float targets":
            check(page.evaluate(TILE_PIXELS, "pad_wide")["lit"] > 0.2, "no float targets: still draws")
        else:
            # The page itself must not fail; three's own console errors are not expected either.
            check(not [e for e in errors if e.startswith("pageerror")], f"{name}: {errors}")
        context.close()
    print("cameras failures: join after run end, version mismatch, graphics fallbacks checked")


def run(browser, base, fails):
    for part in (feed_checks, join_age_checks, loading_checks, view_checks, failure_checks):
        try:
            part(browser, base, fails)
        except Exception as e:  # noqa: BLE001  (a timeout in one part must not hide the others)
            line = traceback.extract_tb(e.__traceback__)[1].lineno if len(traceback.extract_tb(e.__traceback__)) > 1 else 0
            fails.append(f"cameras {part.__name__} (line {line}): {type(e).__name__}: {str(e).splitlines()[0]}")
