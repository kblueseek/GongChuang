"""浏览器看画面：极简 MJPEG 推流服务。

为什么放在 vision_node 里：
  · 摄像头只能有一个主人，别的进程开不了 /dev/video0；
  · 推流只是“把当前这一帧顺手发出去”，不该再起一个抢摄像头的服务。

按需编码（比赛时省资源的关键）：
  · 没有浏览器连 `/stream.mjpg` 时，push() 直接 return，不拷贝、不编码；
  · 有客户端时才有编码线程按 stream_fps 编 JPEG，所有客户端共用同一份；
  · 关掉浏览器标签页 = 客户端数归零 = 立刻停止编码。

画面优先级：
  · 业务画的“调试图”（检测框、环数、统计文字）比原始帧更有用；
  · push(frame, preview=True) 之后 1 秒内，原始帧会被忽略，
    避免画面在“带框 / 不带框”之间来回跳。
"""

from __future__ import annotations

import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer


class PreviewSink:
    """交给业务使用的预览入口。

    业务只做两件事：
        if ctx.preview is not None and ctx.preview.active():   # 有人在看吗
            ...
            ctx.preview(vis)                                   # 把这一帧推出去
    """

    def __init__(self, streamer: "MjpegStreamer"):
        self._streamer = streamer

    def active(self) -> bool:
        return self._streamer.has_clients()

    def __call__(self, frame) -> None:
        self._streamer.push(frame, preview=True)


class MjpegStreamer:
    """HTTP MJPEG 服务。线程模型：

      · 一个 HTTP 服务线程（ThreadingHTTPServer），每个浏览器一个处理线程；
      · 一个编码线程，只有有客户端且有新帧时才工作；
      · push() 由视觉线程调用，只负责“存最新一帧”，不做 JPEG 编码。
    """

    def __init__(self, host: str = '0.0.0.0', port: int = 8081,
                 fps: float = 8.0, quality: int = 60,
                 max_width: int = 640, rotate: int = 0):
        import cv2

        self._cv2 = cv2
        self.port = int(port)
        self.fps = max(1.0, float(fps))
        self.quality = max(10, min(95, int(quality)))
        self.max_width = max(160, int(max_width))
        # 原始帧的旋转角（业务推来的调试图已经转过，不再重复转）
        rotate = int(rotate) % 360
        self.rotate = rotate if rotate in (90, 180, 270) else 0

        self._cond = threading.Condition()
        self._clients = 0
        self._running = True

        # 最新一帧（已缩放到 max_width）和它的序号
        self._frame = None
        self._frame_seq = 0
        self._frame_t = 0.0

        # 编码结果
        self._jpeg = None
        self._jpeg_seq = 0

        # 限频 / 调试图优先
        self._min_interval = 1.0 / self.fps
        self._last_push = 0.0
        self._last_preview = 0.0

        self._httpd = ThreadingHTTPServer((host, self.port), _Handler)
        self._httpd.daemon_threads = True
        self._httpd.streamer = self        # 处理线程从这里拿 streamer

        self._http_thread = threading.Thread(
            target=self._httpd.serve_forever, name='mjpeg-http', daemon=True)
        self._http_thread.start()

        self._encode_thread = threading.Thread(
            target=self._encode_loop, name='mjpeg-encode', daemon=True)
        self._encode_thread.start()

    # ---------------- 给视觉线程调用 ----------------

    def push(self, frame, preview: bool = False) -> None:
        """存下最新一帧。没人看时直接返回，几乎零开销。"""
        if frame is None:
            return
        now = time.monotonic()
        with self._cond:
            if self._clients <= 0:
                return
            if not preview and now - self._last_preview < 1.0:
                return          # 业务正在推调试图，原始帧让位
            if now - self._last_push < self._min_interval:
                return          # 限频：别每帧都缩图
            self._last_push = now
            if preview:
                self._last_preview = now

            # 原始帧按安装角度转正；调试图是业务旋转后画的，不再转。
            if not preview and self.rotate:
                frame = self._cv2.rotate(frame, {
                    90: self._cv2.ROTATE_90_CLOCKWISE,
                    180: self._cv2.ROTATE_180,
                    270: self._cv2.ROTATE_90_COUNTERCLOCKWISE,
                }[self.rotate])

            # 缩图在视觉线程里做，但只在有人看的时候做（上面已经过滤）。
            # 缩完就是新的 ndarray，不需要再 copy；不缩就复制一份，
            # 防止业务接下来往原图上画框时把推流用的帧改花。
            h, w = frame.shape[:2]
            if w > self.max_width:
                scale = self.max_width / float(w)
                self._frame = self._cv2.resize(
                    frame, (self.max_width, int(round(h * scale))),
                    interpolation=self._cv2.INTER_AREA)
            else:
                self._frame = frame.copy()
            self._frame_t = now
            self._frame_seq += 1
            self._cond.notify_all()

    def has_clients(self) -> bool:
        with self._cond:
            return self._clients > 0

    @property
    def running(self) -> bool:
        return self._running

    # ---------------- HTTP 处理线程调用 ----------------

    def add_client(self) -> None:
        with self._cond:
            self._clients += 1
            self._cond.notify_all()

    def remove_client(self) -> None:
        with self._cond:
            self._clients = max(0, self._clients - 1)
            self._cond.notify_all()

    def wait_jpeg(self, seen_seq: int, timeout: float = 2.0):
        """等一份比 seen_seq 新的 JPEG；超时返回 (seen_seq, None)。"""
        with self._cond:
            self._cond.wait_for(
                lambda: (not self._running) or self._jpeg_seq > seen_seq,
                timeout=timeout)
            if (not self._running or self._jpeg_seq <= seen_seq
                    or self._jpeg is None):
                return seen_seq, None
            return self._jpeg_seq, self._jpeg

    def latest_jpeg(self):
        with self._cond:
            return self._jpeg

    def status(self) -> dict:
        with self._cond:
            age = (time.monotonic() - self._frame_t) if self._frame_t else None
            return {
                'clients': self._clients,
                'fps': round(self.fps, 1),
                'max_width': self.max_width,
                'quality': self.quality,
                'frame_age_s': None if age is None else round(age, 2),
                'frame_seq': self._frame_seq,
                'jpeg_seq': self._jpeg_seq,
            }

    # ---------------- 编码线程 ----------------

    def _encode_loop(self) -> None:
        seen = -1
        while True:
            with self._cond:
                while (self._running and (self._clients <= 0
                                          or self._frame is None
                                          or self._frame_seq == seen)):
                    self._cond.wait(0.5)
                if not self._running:
                    return
                frame = self._frame
                seen = self._frame_seq

            jpeg = self._encode(frame)
            if jpeg is None:
                continue
            with self._cond:
                self._jpeg = jpeg
                self._jpeg_seq += 1
                self._cond.notify_all()

    def _encode(self, frame):
        try:
            ok, buf = self._cv2.imencode(
                '.jpg', frame,
                [int(self._cv2.IMWRITE_JPEG_QUALITY), self.quality])
            return buf.tobytes() if ok else None
        except Exception:       # noqa: BLE001 - 单帧编码失败不能带走节点
            return None

    # ---------------- 退出 ----------------

    def shutdown(self) -> None:
        self._running = False
        with self._cond:
            self._cond.notify_all()
        try:
            self._httpd.shutdown()
        except Exception:       # noqa: BLE001
            pass
        try:
            self._httpd.server_close()
        except Exception:       # noqa: BLE001
            pass


_PAGE = """<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>视觉画面 - 树莓派</title>
<style>
  :root { color-scheme: dark; }
  body { margin: 0; background: #0b0f14; color: #dde3ea;
         font-family: system-ui, "Noto Sans CJK SC", sans-serif; }
  header { padding: 10px 16px; background: #151b23;
           border-bottom: 1px solid #263141; display: flex;
           gap: 16px; align-items: baseline; flex-wrap: wrap; }
  h1 { font-size: 16px; margin: 0; font-weight: 600; }
  .hint { color: #8a97a6; font-size: 12px; }
  main { padding: 12px 16px 24px; }
  img { display: block; width: 100%; max-width: 1100px;
        background: #000; border: 1px solid #263141; border-radius: 6px; }
  #status { margin-top: 8px; font-size: 12px; color: #9aa7b4;
            font-variant-numeric: tabular-nums; }
  .off { color: #ff8a65; }
</style>
</head>
<body>
<header>
  <h1>视觉画面</h1>
  <span class="hint">调视觉时打开这个页面；关门标签页推流立刻停止（零开销）</span>
</header>
<main>
  <img id="view" src="/stream.mjpg" alt="视觉画面">
  <div id="status">连接中…</div>
</main>
<script>
  const img = document.getElementById('view');
  const info = document.getElementById('status');
  let retryTimer = null;
  img.onerror = () => {
    info.className = 'off';
    info.textContent = '画面断开，2 秒后自动重试…（确认 vision_node 在跑）';
    if (retryTimer) return;
    retryTimer = setTimeout(() => {
      retryTimer = null;
      img.src = '/stream.mjpg?t=' + Date.now();
    }, 2000);
  };
  async function poll() {
    try {
      const r = await fetch('/status.json', {cache: 'no-store'});
      const s = await r.json();
      info.className = '';
      info.textContent =
        `客户端 ${s.clients} | 编码 ${s.jpeg_seq} 帧 | ` +
        `目标 ${s.fps} fps | 宽 ${s.max_width}px | 质量 ${s.quality}` +
        (s.frame_age_s === null ? '' : ` | 最近一帧 ${s.frame_age_s}s 前`);
    } catch (e) {
      info.className = 'off';
      info.textContent = '服务未响应，2 秒后重试…';
    }
  }
  poll();
  setInterval(poll, 2000);
</script>
</body>
</html>
"""


class _Handler(BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.0'

    def log_message(self, fmt, *args):   # 别刷屏
        pass

    @property
    def streamer(self) -> MjpegStreamer:
        return self.server.streamer       # type: ignore[attr-defined]

    def do_GET(self):                     # noqa: N802 - BaseHTTPRequestHandler 约定
        path = self.path.split('?', 1)[0]
        if path == '/':
            body = _PAGE.encode('utf-8')
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)
        elif path == '/stream.mjpg':
            self._stream()
        elif path == '/snapshot.jpg':
            jpeg = self.streamer.latest_jpeg()
            if jpeg is None:
                self.send_error(503, 'no frame yet')
                return
            self.send_response(200)
            self.send_header('Content-Type', 'image/jpeg')
            self.send_header('Content-Length', str(len(jpeg)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(jpeg)
        elif path == '/status.json':
            body = json.dumps(self.streamer.status(),
                              ensure_ascii=False).encode('utf-8')
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)
        else:
            self.send_error(404)

    def _stream(self):
        s = self.streamer
        self.send_response(200)
        self.send_header('Content-Type',
                         'multipart/x-mixed-replace; boundary=frame')
        self.send_header('Cache-Control', 'no-store, no-cache, must-revalidate')
        self.send_header('Pragma', 'no-cache')
        self.send_header('Connection', 'close')
        self.end_headers()

        s.add_client()
        seen = -1
        try:
            while s.running:
                seen, jpeg = s.wait_jpeg(seen, timeout=2.0)
                if jpeg is None:
                    continue
                self.wfile.write(b'--frame\r\n')
                self.wfile.write(b'Content-Type: image/jpeg\r\n')
                self.wfile.write(
                    b'Content-Length: ' + str(len(jpeg)).encode() + b'\r\n\r\n')
                self.wfile.write(jpeg)
                self.wfile.write(b'\r\n')
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass          # 浏览器关了，正常
        finally:
            s.remove_client()
