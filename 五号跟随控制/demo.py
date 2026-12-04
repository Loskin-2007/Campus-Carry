"""用项目原控制器生成答辩页的回放数据，运行期间不打开硬件串口。"""
import copy
import argparse
import json
import re
import zipfile
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from controller import Controller, DEFAULT_INPUT, SerialFollower
from serial_v7 import V7Link


class MemoryPort:
    def __init__(self):
        self.rx = bytearray()
        self.tx = []

    @property
    def in_waiting(self):
        return len(self.rx)

    def read(self, n):
        data = bytes(self.rx[:n])
        del self.rx[:n]
        return data

    def write(self, data):
        self.tx.append(data)
        return len(data)


def observe(template, index, h=.13, x=0):
    p = copy.deepcopy(template)
    p["frame_id"] = index
    height = round(h * 480)
    center = round((x + 1) * 320)
    p["target"].update(target_x=center, target_y=240, err_x=center / 320 - 1,
                       h_ratio=height / 480, area_ratio=height**2 / (640 * 480),
                       bbox=[center - height // 2, 240 - height // 2, height, height])
    return p


def d_line(front=80, state=0):
    return f"D -1 -1 {front} -1 -1 0 0 0 0 {state} 2\n".encode("ascii")


def simulate(ticks, resume=.18):
    port = MemoryPort()
    follower = SerialFollower(Controller(resume_h=resume), V7Link(port))
    rows = []
    for i, (p, raw) in enumerate(ticks):
        now = i / 25
        port.rx.extend(raw)
        follower.step(p, now)
        cmd = port.tx[-1].decode("ascii").rstrip("\n")
        left, right = [0, 0] if cmd == "X" else map(int, cmd.split()[1:])
        d = follower.telemetry
        target = p["target"] if p else {}
        rows.append(dict(ms=i*40, frame=p["frame_id"] if p else None,
                         action=p["motion"]["action"] if p else None,
                         intent=p["motion"]["reason"] if p else None,
                         x=target.get("err_x"), h=target.get("h_ratio"),
                         front=d.front_cm if d else None, state=d.state if d else None,
                         age=round(1000*(now-follower.received_at)) if d else None,
                         command=cmd, left=left, right=right, reason=follower.controller.reason))
    return rows


def scenarios():
    with zipfile.ZipFile(DEFAULT_INPUT) as archive:
        original = [json.loads(s) for s in archive.read("examples.jsonl").splitlines() if s.strip()]
    ticks = [(p, d_line() if i % 5 in (0, 3) else b"") for i, p in enumerate(original)]
    base = original[0]
    # 25 Hz 控制与约 10 Hz 遥测均由虚拟时钟调度。
    approach = [(observe(base, i, h, x), d_line() if i % 5 in (0, 3) else b"")
                for i, (h, x) in enumerate(((.19, 0), (.14, 0), (.14, .32), (.19, 0),
                                             (.21, 0), (.19, 0), (.17, 0)))]
    protection = []
    for i in range(16):
        p = None if i in (8, 9) else observe(base, i)
        raw = {0: d_line(), 3: d_line(20, 2), 5: d_line(-1), 8: d_line(),
               10: d_line(), 13: d_line()}.get(i, b"")
        protection.append((p, raw))
    interruption = []
    for i in range(24):
        p = None if 1 <= i <= 8 else observe(base, i)
        raw = d_line() if i in (0, 3, 5, 8, 10, 22) else b""
        interruption.append((p, raw))
    return {"handoff": simulate(ticks), "approach": simulate(approach),
            "compare": simulate(approach, resume=.16),
            "protection": simulate(protection), "interruption": simulate(interruption)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--preview", action="store_true", help="在本机临时预览答辩页")
    args = parser.parse_args()
    page = Path(__file__).with_name("软件详细设计演示.html")
    payload = json.dumps(scenarios(), ensure_ascii=False, separators=(",", ":")).replace("<", r"\u003c")
    before = page.read_text(encoding="utf-8")
    pattern = r'(<script type="application/json" id="trace-data">).*?(</script>)'
    after, count = re.subn(pattern, lambda m: m[1] + payload + m[2], before, flags=re.S)
    if count != 1:
        raise ValueError("演示页的数据区缺失或重复")
    page.write_text(after, encoding="utf-8")
    if not args.preview:
        print(page)
        return
    class Preview(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path != "/":
                self.send_error(404)
                return
            content = page.read_bytes()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(content)))
            self.end_headers()
            self.wfile.write(content)
    with ThreadingHTTPServer(("127.0.0.1", 0), Preview) as server:
        print(f"http://127.0.0.1:{server.server_port}/", flush=True)
        server.serve_forever()


if __name__ == "__main__":
    main()
