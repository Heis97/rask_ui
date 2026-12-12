#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Эмулятор «шлюз + плата» для проверки rask_ui.py без железа.

Слушает TCP 62000 как tcp_to_udp_rask, принимает строки «num1 M5xx ...» и шлёт телеметрию
в формате прошивки Marlin-2.1.2.5-rask (кадры 0/1/2) с хвостом шлюза « rask p0..p8».

Модель упрощённая: моторы едут с заданной скоростью, лифты — между нижним (0 мм) и
верхним (300 мм) концевиком, у аутригеров и X концевик на 0 мм. Тормоза — как в прошивке:
отпускание перед движением, пауза D, зажатие через T после остановки.

Запуск:  python rask_sim.py   (затем в rask_ui подключиться к 127.0.0.1:62000)
"""
import random
import socket
import threading
import time

N = 9
LIFT_TOP_MM = 300.0


class Board:
    def __init__(self):
        self.spm = [100.0] * N
        self.dir = [1] * N
        self.home_dir = [-1, -1, -1, -1, -1, -1, -1, -1, -1]
        self.vel = [2.0] * N
        # физическое положение (мм) и счётчик платы (шаги) — до базирования не совпадают
        self.phys = [random.uniform(20, 120) for _ in range(4)] + [random.uniform(5, 40) for _ in range(5)]
        self.offset = [random.uniform(-50, 50) for _ in range(N)]
        self.target = [None] * N            # цель в мм (счётчик платы)
        self.homing = [False] * N
        self.homed = [False] * N
        self.limit = [0] * N
        self.refused = [0] * N
        self.hold_until = [0.0] * N
        self.brake_motor = [0, 1, 2, 3]
        self.brake_rel = [False] * 4
        self.brake_idle = [0.0] * 4
        self.brake_auto, self.brake_level, self.group_stop_on_limit = 1, 1, 1
        self.on_delay, self.off_delay = 0.2, 0.3
        self.group_mask = 0
        self.end_en = (1 << N) - 1
        self.jog_mask, self.jog_last, self.jog_timeout = 0, 0.0, 0.4
        self.line = 0
        self.lock = threading.Lock()

    def pos_mm(self, i):
        return self.phys[i] + self.offset[i]

    # концевики: лифты 0..3 — низ (0 мм) и верх, остальные — один на 0 мм
    def end_min(self, i):
        return i < 4 and self.phys[i] <= 0.0

    def end_max(self, i):
        return i < 4 and self.phys[i] >= LIFT_TOP_MM

    def end_home(self, i):
        return i >= 4 and self.phys[i] <= 0.0

    def hit(self, i, d):
        if not (self.end_en >> i & 1):
            return False
        if d > 0:
            return self.end_max(i) or (self.home_dir[i] > 0 and self.end_home(i))
        return self.end_min(i) or (self.home_dir[i] < 0 and self.end_home(i))

    def brake_of(self, i):
        for b, m in enumerate(self.brake_motor):
            if m == i:
                return b
        return -1

    def start(self, i, target_mm, group=False):
        d = 1 if target_mm > self.pos_mm(i) else -1
        if abs(target_mm - self.pos_mm(i)) < 1e-9:
            return
        if not self.homing[i] and self.hit(i, d):
            self.limit[i] = 1
            return
        b = self.brake_of(i)
        if b >= 0 and not self.brake_auto and not self.brake_rel[b]:
            self.refused[i] = 1
            return
        self.limit[i] = self.refused[i] = 0
        if b >= 0 and self.brake_auto and not self.brake_rel[b]:
            self.brake_rel[b] = True
            self.hold_until[i] = time.time() + self.on_delay
        self.target[i] = target_mm

    def stop(self, i):
        self.target[i] = None
        self.homing[i] = False

    def moving(self, i):
        return self.target[i] is not None

    def cmd(self, line):
        line = line.strip()
        if not line.startswith("num1"):
            return
        t = line[4:].split()
        if not t:
            return
        code = t[0]
        p = {}
        for w in t[1:]:
            try:
                p[w[0]] = float(w[1:]) if len(w) > 1 else None
            except ValueError:
                p[w[0]] = None
        with self.lock:
            self.line += 1
            if code == "M587":
                if "F" in p or "W" in p:
                    return
                i = int(p.get("I", -1) or 0)
                if not 0 <= i < N:
                    return
                if "R" in p: self.spm[i] = p["R"]
                if "D" in p: self.dir[i] = int(p["D"])
                if "K" in p: self.home_dir[i] = int(p["K"])
                if "V" in p: self.vel[i] = p["V"]
                if "S" in p:
                    d = p["S"] / self.spm[i] if "L" in p else p["S"]      # L — в шагах
                    if d == 0: self.stop(i)
                    else: self.start(i, self.pos_mm(i) + d)
                if "P" in p: self.start(i, p["P"])
                if "H" in p and self.end_en >> i & 1:
                    self.homing[i] = True
                    self.start(i, self.pos_mm(i) + self.home_dir[i] * 100000)
            elif code == "M594":
                m = int(p.get("G", 0) or 0)
                idx = [i for i in range(N) if m >> i & 1]
                if "T" in p:
                    for i in idx: self.stop(i)
                    return
                if "V" in p:
                    for i in idx: self.vel[i] = p["V"]
                for i in idx:
                    if "S" in p: self.start(i, self.pos_mm(i) + (p["S"] / self.spm[i] if "L" in p else p["S"]), True)
                    elif "P" in p: self.start(i, p["P"], True)
                    elif "H" in p and self.end_en >> i & 1:
                        self.homing[i] = True
                        self.start(i, self.pos_mm(i) + self.home_dir[i] * 100000, True)
                # общий старт: все ждут самый поздний тормоз
                hu = max([self.hold_until[i] for i in idx] + [0])
                for i in idx:
                    self.hold_until[i] = hu
                self.group_mask = sum(1 << i for i in idx if self.moving(i))
            elif code == "M595":
                if "G" in p: m = int(p["G"] or 0)
                elif "I" in p: m = 1 << int(p["I"] or 0)
                else: return
                idx = [i for i in range(N) if m >> i & 1]
                if "T" in p:
                    for i in idx:
                        if self.jog_mask >> i & 1: self.stop(i)
                    self.jog_mask &= ~m
                    return
                if "D" not in p: return
                self.jog_last = time.time()
                if "S" not in p: return               # повтор — только таймер
                d = 1 if (p["D"] or 1) > 0 else -1
                if "V" in p:
                    for i in idx: self.vel[i] = p["V"]
                for i in idx:
                    self.start(i, self.pos_mm(i) + d * 100000, True)
                    if self.moving(i): self.jog_mask |= 1 << i
                hu = max([self.hold_until[i] for i in idx] + [0])
                for i in idx: self.hold_until[i] = hu
                self.group_mask = self.jog_mask
            elif code == "M592":
                if "A" in p: self.brake_auto = int(p["A"])
                if "L" in p: self.brake_level = int(p["L"])
                if "D" in p: self.on_delay = p["D"] / 1000
                if "T" in p: self.off_delay = p["T"] / 1000
                if "G" in p: self.group_stop_on_limit = int(p["G"])
                if "E" in p: self.end_en = int(p["E"])
                if "I" in p:
                    b = int(p["I"])
                    if 0 <= b < 4:
                        if "X" in p: self.brake_motor[b] = int(p["X"])
                        if "S" in p:
                            self.brake_rel[b] = bool(p["S"])
                            self.brake_idle[b] = time.time()
                if "Q" in p:
                    self.brake_rel = [False] * 4
            elif code == "M589" and "S" in p:
                for i in range(N): self.stop(i)
                self.jog_mask = 0

    def step(self, dt):
        now = time.time()
        with self.lock:
            if self.jog_mask and now - self.jog_last > self.jog_timeout:   # сторожевой таймер
                for i in range(N):
                    if self.jog_mask >> i & 1: self.stop(i)
                self.jog_mask = 0
            for i in range(N):
                if self.jog_mask >> i & 1 and not self.moving(i): self.jog_mask &= ~(1 << i)
            for i in range(N):
                if not self.moving(i) or now < self.hold_until[i]:
                    continue
                d = 1 if self.target[i] > self.pos_mm(i) else -1
                if self.hit(i, d):
                    if self.homing[i]:
                        self.homing[i] = False
                        self.homed[i] = True
                        self.offset[i] = -self.phys[i]        # база = 0 мм
                    else:
                        self.limit[i] = 1
                        if self.group_stop_on_limit and self.group_mask >> i & 1:
                            for j in range(N):
                                if self.group_mask >> j & 1: self.stop(j)
                    self.target[i] = None
                    continue
                dx = self.vel[i] * dt
                rest = self.target[i] - self.pos_mm(i)
                if abs(rest) <= dx:
                    self.phys[i] += rest
                    self.target[i] = None
                else:
                    self.phys[i] += d * dx
            for b in range(4):
                m = self.brake_motor[b]
                if not (0 <= m < N) or not self.brake_auto or not self.brake_rel[b]:
                    continue
                if self.moving(m):
                    self.brake_idle[b] = now
                elif now - self.brake_idle[b] > self.off_delay:
                    self.brake_rel[b] = False

    def frames(self):
        with self.lock:
            bits = lambda f: "".join("1" if f(i) else "0" for i in range(N))
            mv = 1 if any(self.moving(i) for i in range(N)) else 0
            head = "st1 %d 200 %%d %d0000 " % (self.line, mv)
            f0 = head % 0 + " ".join([
                "0", "00111", bits(lambda i: self.hit(i, self.home_dir[i])), "2500", "123456", "000",
                "11111111", "00000000", "230",
                bits(self.end_min), bits(self.end_max), bits(self.end_home),
                bits(lambda i: self.limit[i]), bits(lambda i: self.homed[i]), bits(lambda i: self.homing[i]),
                "".join("1" if r else "0" for r in self.brake_rel),
                "%d%d%d" % (self.brake_auto, self.brake_level, self.group_stop_on_limit),
                bits(lambda i: self.refused[i]), bits(self.moving),
                bits(lambda i: self.end_en >> i & 1)]) + " 0 0 0 "
            f1 = head % 1 + " ".join(str(int(self.pos_mm(i) * self.spm[i])) for i in range(N)) + " "
            f2 = head % 2 + "2500 0 0 "
            tail = " 00000 0 0 0 0 0 0 0 0 0 AUTO 0 0 0 0 0 0 000 rask " + " ".join(
                "%.3f" % self.pos_mm(i) for i in range(N))
        return [f + tail for f in (f0, f1, f2)]


def serve():
    board = Board()

    def physics():
        prev = time.time()
        while True:
            time.sleep(0.01)
            now = time.time()
            board.step(now - prev)
            prev = now

    threading.Thread(target=physics, daemon=True).start()
    srv = socket.socket()
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("0.0.0.0", 62000))
    srv.listen(1)
    print("эмулятор шлюза РАСК: порт 62000")
    while True:
        c, a = srv.accept()
        print("клиент", a)
        c.settimeout(0.005)
        buf = b""
        k = 0
        try:
            while True:
                try:
                    d = c.recv(4096)
                    if not d:
                        break
                    buf += d
                    *lines, buf = buf.split(b"\n")
                    for ln in lines:
                        s = ln.decode(errors="replace")
                        print("<", s)
                        board.cmd(s)
                except socket.timeout:
                    pass
                fr = board.frames()
                c.sendall((fr[k % 3] + "\n").encode())
                k += 1
        except OSError:
            pass
        c.close()
        print("клиент отключился")


if __name__ == "__main__":
    serve()
