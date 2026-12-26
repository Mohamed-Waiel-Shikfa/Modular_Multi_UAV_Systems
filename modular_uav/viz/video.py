"""Replay to video (task: replay with replay_video) and still screenshots of the replay viewer.

Headless Chromium driven over the DevTools protocol (the `websockets` package; no Playwright needed):
open the viewer with ?video=1 (controls hidden, the camera turns slowly with sim time), then for every
output frame set the viewer's clock (window.replay.seek(t), t = frame / 30 x replay_video_speed), take a
replay_video_size x replay_video_scale screenshot and pipe it to ffmpeg (H.264, yuv420p, 30 fps). The browser may only reach
127.0.0.1 (every other host fails to resolve): the viewer is self-contained (viz/replay/vendor).

Chromium: $REPLAY_CHROMIUM, else Playwright's cached build (~/.cache/ms-playwright), else chromium or
google-chrome on PATH. WebGL runs on SwiftShader (CPU), about 0.2 s per frame.
"""
import asyncio
import base64
import json
import os
import shutil
import subprocess
import tempfile
import time
import urllib.request
from pathlib import Path

W, H, FPS = 1920, 1080, 30


def chromium():
    env = os.environ.get("REPLAY_CHROMIUM")
    if env:
        return env
    cache = Path.home() / ".cache" / "ms-playwright"
    for pattern in ("chromium_headless_shell-*/chrome-headless-shell-linux64/chrome-headless-shell",
                    "chromium-*/chrome-linux64/chrome"):
        found = sorted(cache.glob(pattern))
        if found:
            return str(found[-1])
    for name in ("chromium", "chromium-browser", "google-chrome"):
        if shutil.which(name):
            return shutil.which(name)
    raise SystemExit("replay video: no Chromium found; set REPLAY_CHROMIUM to a Chromium or Chrome binary")


class Page:
    """One headless Chromium page (async context manager): open(url), seek(t), shot() -> image bytes."""

    def __init__(self, width=W, height=H, scale=1):
        self.w, self.h, self.scale, self.n = width, height, scale, 0

    async def __aenter__(self):
        import websockets
        # the browser's helper processes can still write here for a moment after it has ended
        self.tmp = tempfile.TemporaryDirectory(ignore_cleanup_errors=True)
        self.proc = subprocess.Popen(
            [chromium(), "--headless", "--remote-debugging-port=0", f"--user-data-dir={self.tmp.name}",
             f"--window-size={self.w},{self.h}", "--hide-scrollbars", f"--force-device-scale-factor={self.scale}",
             "--use-angle=swiftshader", "--enable-unsafe-swiftshader", "--no-first-run",
             "--host-resolver-rules=MAP * ~NOTFOUND , EXCLUDE 127.0.0.1", "about:blank"],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        port_file = Path(self.tmp.name) / "DevToolsActivePort"
        end = time.monotonic() + 60                           # a busy computer needs its time
        while not (port_file.exists() and port_file.read_text().strip()):
            if self.proc.poll() is not None or time.monotonic() > end:
                self.proc.kill()
                raise RuntimeError(f"{chromium()} did not start. Set REPLAY_CHROMIUM to another Chromium or Chrome")
            await asyncio.sleep(0.05)
        port = port_file.read_text().split()[0]
        targets = json.loads(urllib.request.urlopen(f"http://127.0.0.1:{port}/json/list", timeout=10).read())
        ws = next(t["webSocketDebuggerUrl"] for t in targets if t["type"] == "page")
        self.ws = await websockets.connect(ws, max_size=None)
        await self.call("Emulation.setDeviceMetricsOverride", width=self.w, height=self.h, deviceScaleFactor=self.scale, mobile=False)
        return self

    async def __aexit__(self, *exc):
        await self.ws.close()
        self.proc.terminate()
        self.proc.wait(timeout=10)
        self.tmp.cleanup()

    async def call(self, method, **params):
        self.n += 1
        await self.ws.send(json.dumps({"id": self.n, "method": method, "params": params}))
        while True:
            msg = json.loads(await self.ws.recv())
            if msg.get("method") == "Page.javascriptDialogOpening":                 # it waits for an answer, and nothing else goes on
                raise RuntimeError(f"the page asks: {msg['params']['message']}")
            if msg.get("id") == self.n:
                if "error" in msg:
                    raise RuntimeError(f"{method}: {msg['error']}")
                return msg.get("result", {})

    async def eval(self, expr, wait=True):
        r = await self.call("Runtime.evaluate", expression=expr, awaitPromise=wait, returnByValue=True)
        if "exceptionDetails" in r:
            raise RuntimeError(f"page error: {r['exceptionDetails'].get('text')} {r['exceptionDetails'].get('exception', {}).get('description', '')}")
        return r.get("result", {}).get("value")

    async def open(self, url, timeout=90):
        await self.call("Page.navigate", url=url)
        for _ in range(int(timeout / 0.25)):
            await asyncio.sleep(0.25)
            state = await self.eval("[document.getElementById('app')?.dataset.state, !!(window.replay && window.replay.ready)]")
            if state and state[0] == "error":
                raise RuntimeError(await self.eval("document.getElementById('status').textContent"))
            if state and state[1]:
                return
        raise RuntimeError(f"replay viewer did not get ready in {timeout} s: {url}")

    async def seek(self, t):
        await self.eval(f"window.replay.seek({t:.6f})")

    async def shot(self, fmt="jpeg"):
        r = await self.call("Page.captureScreenshot", format=fmt, **({"quality": 94} if fmt == "jpeg" else {}))
        return base64.b64decode(r["data"])


async def _render(url, out, speed, size=(W, H), scale=1):
    async with Page(*size, scale=scale) as page:
        await page.open(url)
        T = await page.eval("window.replay.duration")
        frames = int(T / speed * FPS) + 1
        Path(out).parent.mkdir(parents=True, exist_ok=True)
        ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "image2pipe", "-c:v", "mjpeg",
                               "-framerate", str(FPS), "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p",
                               "-crf", "18", "-preset", "medium", "-movflags", "+faststart", str(out)],
                              stdin=subprocess.PIPE)
        for i in range(frames):
            await page.seek(min(i * speed / FPS, T))
            ff.stdin.write(await page.shot())
            if i % (5 * FPS) == 0:
                print(f"replay video: {i / FPS:5.1f} / {(frames - 1) / FPS:.1f} s of video")
        ff.stdin.close()
        if ff.wait():
            raise SystemExit("replay video: ffmpeg failed")
    return frames


def render(url, cfg):
    """task: replay with replay_video: the whole replay as an MP4 -> exit code 0."""
    query = f"?video=1&cam={os.environ.get('REPLAY_CAM', 'orbit')}" + ("" if cfg.replay_video_panel else "&panel=0&charts=0")
    if getattr(cfg, "replay_show", None):
        query += "&layers=" + ",".join(cfg.replay_show)
    w, h = cfg.replay_video_size
    s = cfg.replay_video_scale
    frames = asyncio.run(_render(url + query, cfg.replay_video, cfg.replay_video_speed, (w, h), s))
    print(f"replay video saved: {cfg.replay_video} ({frames} frames, {w * s}x{h * s}, {FPS} fps, "
          f"{cfg.replay_video_speed:g}x speed)")
    return 0


async def _screenshot(url, path, width, height):
    async with Page(width, height) as page:
        await page.open(url)
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        Path(path).write_bytes(await page.shot("png"))


def screenshot(url, path, width=1440, height=900):
    """One PNG of the viewer at `url` (query string: t=, cam=, theme=, smoke=1, ...), network limited to localhost."""
    asyncio.run(_screenshot(url, path, width, height))
