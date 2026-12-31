#!/usr/bin/env python3
"""Xem va dieu khien demo loc anh tu laptop qua day USB-Blaster, khong can man hinh VGA.

    python3 fpga/laptop_view.py

Can: Quartus (quartus_stp) va kit da nap soc_demo.sof. Khong can cai them goi Python nao.
Script mo trinh duyet, hien dung noi dung bo nho hien thi doc tu FPGA. Neu khong tim thay
quartus_stp, them:  --quartus ~/altera_lite/25.1std/quartus/bin/quartus_stp
"""
import argparse
import base64
import glob
import http.server
import json
import os
import shutil
import socket
import subprocess
import threading
import time
import urllib.parse
import webbrowser

HERE = os.path.dirname(os.path.abspath(__file__))
NBLK, BLK, SIZE = 171, 60, 10240


def find_stp():
    p = shutil.which("quartus_stp")
    if p:
        return p
    pats = [os.path.join(os.environ.get("QUARTUS_ROOTDIR", "/khong-co"), "bin*", "quartus_stp*")]
    for root in ("~", "/opt", "/usr/local", "C:/"):
        for d in ("intelFPGA*", "altera*"):
            pats += [os.path.join(os.path.expanduser(root), d, "*", "quartus", "bin*", "quartus_stp*")]
            pats += [os.path.join(os.path.expanduser(root), d, "quartus", "bin*", "quartus_stp*")]
    hits = [h for p in pats for h in sorted(glob.glob(p)) if os.path.basename(h) in ("quartus_stp", "quartus_stp.exe")]
    return hits[-1] if hits else None


class Board(threading.Thread):
    """Giu ket noi JTAG, doc lai man hinh moi khi no doi."""

    def __init__(self, stp):
        super().__init__(daemon=True)
        self.stp, self.sw = stp, None            # sw = None: dung cong tac tren kit
        self.mem, self.seq, self.msg = bytes(SIZE), 0, "Dang ket noi kit..."
        self.ok = False

    def ask(self, blk):
        """Doc mot khoi. Tra ve (so lan ghi, 60 byte)."""
        for _ in range(20):
            sw = self.sw
            src = blk | (0 if sw is None else (1 << 18) | (sw << 8))
            self.f.write("%05X\n" % src)
            self.f.flush()
            r = self.f.readline().split(None, 1)
            if not r or r[0] != "OK":
                raise RuntimeError(r[1].strip() if len(r) > 1 else "Mat ket noi voi quartus_stp")
            v = int(r[1], 16)
            if v >> 496 == blk:                  # probe dung cua khoi vua xin
                return (v >> 480) & 0xFFFF, (v & ((1 << 480) - 1)).to_bytes(60, "little")
        raise RuntimeError("FPGA khong tra loi dung khoi")

    def session(self):
        srv = socket.create_server(("127.0.0.1", 0))
        srv.settimeout(1)
        proc = subprocess.Popen([self.stp, "-t", os.path.join(HERE, "jtag_view.tcl"), str(srv.getsockname()[1])],
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, text=True,
                                errors="replace")
        log = []
        reader = threading.Thread(target=lambda: log.extend(proc.stdout), daemon=True)
        reader.start()
        conn = None
        try:
            for _ in range(60):
                try:
                    conn = srv.accept()[0]
                    break
                except socket.timeout:
                    if proc.poll() is not None:
                        reader.join(2)
                        raise RuntimeError("quartus_stp dung som: " + " ".join("".join(log[-4:]).split()))
            if conn is None:
                raise RuntimeError("quartus_stp khong phan hoi sau 60 giay")
            conn.settimeout(30)
            self.f = conn.makefile("rw", newline="\n")
            r = self.f.readline().strip()
            if not r.startswith("HELLO"):
                raise RuntimeError(r[4:] or "Mat ket noi voi quartus_stp")
            print("Da noi:", r[6:])
            self.ok, self.msg, shown = True, r[6:], None
            while True:
                n, _ = self.ask(0)
                if n == shown:
                    time.sleep(0.1)
                    continue
                buf, same = b"", True
                for b in range(NBLK):
                    k, d = self.ask(b)
                    same = same and k == n
                    buf += d
                self.mem = buf[:SIZE]
                self.seq += 1
                shown = n if same else None      # man hinh doi giua chung thi doc lai
        finally:
            self.ok = False
            if conn:
                conn.close()
                self.f.close()
            srv.close()
            try:
                proc.wait(5)
            except subprocess.TimeoutExpired:
                proc.terminate()

    def run(self):
        while True:
            try:
                self.session()
            except (OSError, RuntimeError, ValueError) as e:
                if str(e) != self.msg:
                    print("!!", e)
                self.msg = str(e)
            time.sleep(3)

    def state(self):
        m, rows = self.mem, []
        for r in range(30):
            c = m[8192 + 64 * r:8192 + 64 * r + 40]
            rows.append([[chr(x & 127) if 32 <= x & 127 < 127 else " ", x >> 7] for x in c])
        return {"ok": self.ok, "msg": self.msg, "seq": self.seq, "sw": self.sw, "rows": rows,
                "left": base64.b64encode(m[:4096]).decode(), "right": base64.b64encode(m[4096:8192]).decode()}


def make_handler(board):
    class H(http.server.BaseHTTPRequestHandler):
        def send(self, body, ctype):
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            u = urllib.parse.urlparse(self.path)
            if u.path == "/":
                self.send(open(os.path.join(HERE, "laptop_view.html"), "rb").read(), "text/html; charset=utf-8")
            elif u.path == "/state":
                self.send(json.dumps(board.state()).encode(), "application/json")
            else:
                self.send_error(404)

        def do_POST(self):
            u = urllib.parse.urlparse(self.path)
            v = urllib.parse.parse_qs(u.query).get("v", [""])[0]
            if u.path != "/sw" or not (v == "kit" or (v.isdigit() and int(v) < 1024)):
                return self.send_error(400)
            board.sw = None if v == "kit" else int(v)
            self.send(b"{}", "application/json")

        def log_message(self, *a):
            pass
    return H


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--quartus", help="duong dan toi quartus_stp")
    ap.add_argument("--port", type=int, default=8010)
    ap.add_argument("--no-browser", action="store_true")
    a = ap.parse_args()
    stp = os.path.expanduser(a.quartus) if a.quartus else find_stp()
    if not stp or not os.path.exists(stp):
        ap.error("khong tim thay quartus_stp, hay them --quartus <duong dan>/quartus/bin/quartus_stp")
    print("Dung", stp)
    board = Board(stp)
    srv = http.server.ThreadingHTTPServer(("127.0.0.1", a.port), make_handler(board))
    board.start()
    url = "http://127.0.0.1:%d/" % a.port
    print("Mo", url, "  (Ctrl+C de dung)")
    if not a.no_browser:
        webbrowser.open(url)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
