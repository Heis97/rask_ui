#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
РАСК — интерфейс управления установкой: 4 лифта (тормоз + верхний/нижний концевик),
4 аутригера (по одному концевику) и ось X.

Связь: TCP со шлюзом tcp_to_udp_rask (порт 62000), шлюз — UDP с платой Octopus (W5500).
Команды плате уходят строками «num1 M5xx ...», команды шлюзу — «main M6xx ...».

Моторы на плате:   0..3 — лифты 1..4,  4..7 — аутригеры 1..4,  8 — ось X.

Нужен только Python 3.8+ (tkinter входит в стандартную установку под Windows).
Запуск:  python rask_ui.py
"""

import json
import os
import queue
import socket
import sys
import threading
import time
import tkinter as tk
from tkinter import ttk, messagebox, filedialog

APP_DIR = os.path.dirname(os.path.abspath(sys.argv[0]))
CONFIG_PATH = os.path.join(APP_DIR, "rask_ui_config.json")

N_MOTORS = 9
LIFTS = [0, 1, 2, 3]
OUTRIGS = [4, 5, 6, 7]
AXIS_X = [8]
BRAKES = 4

DEFAULT_CONFIG = {
    "host": "127.0.0.1",
    "port": 62000,
    "settings_json": os.path.join("serv", "settings_printer.json"),
    "names": ["Лифт 1", "Лифт 2", "Лифт 3", "Лифт 4",
              "Аутригер 1", "Аутригер 2", "Аутригер 3", "Аутригер 4", "Ось X"],
    "speed": {"lift": 2.0, "outrig": 2.0, "x": 5.0},
    "step": {"lift": "1", "outrig": "1", "x": "1"},
    # толчок: false — как в BTP_fabion_kaliningrad (M587/M594 S±10000 при нажатии, S0/T при отпускании);
    # true — M595 со сторожевым таймером платы (нужна прошивка с M595)
    "jog_watchdog": False,
    # подключаться к шлюзу сразу при запуске и переподключаться при обрыве
    "auto_connect": True,
    # при первом подключении после запуска интерфейса выключить учёт концевиков у всех моторов (M592 E0)
    "ends_off_on_start": True,
}
JOG_DIST_MM = 10000     # как в BTP: ход ограничат концевики и мягкие пределы

# поля кадра 0 телеметрии платы (поле 0 — «st1»)
F_FLAGS = 4
F_END_HOME_DIR = 7
F_END_MIN, F_END_MAX, F_END_HOME = 14, 15, 16
F_LIMIT, F_HOMED, F_HOMING = 17, 18, 19
F_BRAKES, F_BRAKE_MODE, F_REFUSED, F_MOVING = 20, 21, 22, 23
F_END_EN = 24          # концевики мотора включены (M592 E)

C_OFF = "#d9d9d9"
C_ON = "#3cb371"      # зелёный
C_HIT = "#e74c3c"     # красный
C_WARN = "#f39c12"    # оранжевый
C_BLUE = "#4a90d9"


def load_config():
    cfg = json.loads(json.dumps(DEFAULT_CONFIG))
    try:
        with open(CONFIG_PATH, encoding="utf-8") as f:
            user = json.load(f)
        for k, v in user.items():
            if isinstance(v, dict) and isinstance(cfg.get(k), dict):
                cfg[k].update(v)
            else:
                cfg[k] = v
    except (OSError, ValueError):
        pass
    if len(cfg.get("names", [])) < N_MOTORS:
        cfg["names"] = DEFAULT_CONFIG["names"]
    return cfg


def save_config(cfg):
    try:
        with open(CONFIG_PATH, "w", encoding="utf-8") as f:
            json.dump(cfg, f, ensure_ascii=False, indent=2)
    except OSError:
        pass


def fmt(v, nd=2):
    s = ("%." + str(nd) + "f") % v
    return s.rstrip("0").rstrip(".") if "." in s else s


def mask_of(motors):
    m = 0
    for i in motors:
        m |= 1 << i
    return m


# ---------------------------------------------------------------------------
#  Связь со шлюзом
# ---------------------------------------------------------------------------
class GatewayLink:
    """TCP-клиент шлюза. Принимает поток телеметрии в отдельном потоке и хранит последнее состояние."""

    def __init__(self, log):
        self.log = log
        self.sock = None
        self.lock = threading.Lock()
        self.thread = None
        self.running = False
        self.state = self._empty_state()
        self.packets = 0
        self.last_rx = 0.0

    @staticmethod
    def _empty_state():
        return {
            "frame0": None,           # список полей последнего кадра 0
            "pos_steps": [0] * N_MOTORS,
            "pos_mm": None,           # положения в мм от шлюза (после слова rask)
            "line": 0,
        }

    @property
    def connected(self):
        return self.sock is not None

    def connect(self, host, port):
        self.disconnect()
        s = socket.create_connection((host, int(port)), timeout=3)
        s.settimeout(0.5)
        s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.sock = s
        self.running = True
        self.state = self._empty_state()
        self.thread = threading.Thread(target=self._rx_loop, daemon=True)
        self.thread.start()

    def disconnect(self):
        self.running = False
        s, self.sock = self.sock, None
        if s:
            try:
                s.close()
            except OSError:
                pass

    def send(self, line):
        if not self.sock:
            self.log("нет связи со шлюзом: " + line, err=True)
            return False
        try:
            self.sock.sendall((line.strip() + "\n").encode("ascii", errors="replace"))
            if not (line.startswith("num1 M595") and " S" not in line and " T" not in line):
                self.log("> " + line.strip())          # повторы толчка в журнал не пишем
            return True
        except OSError as e:
            self.log("ошибка отправки: %s" % e, err=True)
            self.disconnect()
            return False

    def _rx_loop(self):
        buf = b""
        while self.running and self.sock:
            try:
                data = self.sock.recv(65536)
                if not data:
                    raise OSError("шлюз закрыл соединение")
            except socket.timeout:
                continue
            except OSError as e:
                if self.running:
                    self.log("связь со шлюзом потеряна: %s" % e, err=True)
                self.sock = None
                break
            buf += data
            if len(buf) > 1_000_000:          # защита от «залипания»
                buf = buf[-100_000:]
            *lines, buf = buf.split(b"\n")
            # телеметрии много (до 1000 строк/с) — разбираем только последние строки каждого вида
            for raw in lines[-60:]:
                self._parse(raw.decode("ascii", errors="replace"))
            self.packets += len(lines)

    def _parse(self, line):
        t = line.split(" ")
        if len(t) < 5 or not t[0].startswith("st"):
            return
        try:
            cur_send = int(t[3])
        except ValueError:
            return
        with self.lock:
            self.last_rx = time.time()
            try:
                self.state["line"] = int(t[1])
            except ValueError:
                pass
            if cur_send == 0 and len(t) > F_MOVING:
                self.state["frame0"] = t
            elif cur_send == 1:
                for i in range(N_MOTORS):
                    try:
                        self.state["pos_steps"][i] = int(t[5 + i])
                    except (ValueError, IndexError):
                        pass
            if "rask" in t:
                k = t.index("rask")
                vals = []
                for x in t[k + 1:k + 1 + N_MOTORS]:
                    try:
                        vals.append(float(x))
                    except ValueError:
                        vals.append(None)
                if len(vals) == N_MOTORS:
                    self.state["pos_mm"] = vals

    def snapshot(self):
        with self.lock:
            st = dict(self.state)
            st["pos_steps"] = list(self.state["pos_steps"])
            st["age"] = time.time() - self.last_rx if self.last_rx else None
            return st


# ---------------------------------------------------------------------------
#  Интерфейс
# ---------------------------------------------------------------------------
class Indicator(tk.Label):
    def __init__(self, master, text, width=6):
        super().__init__(master, text=text, width=width, bg=C_OFF, relief="groove", bd=1,
                         font=("Segoe UI", 9))

    def set(self, color, text=None):
        if self.cget("bg") != color:
            self.config(bg=color)
        if text is not None and self.cget("text") != text:
            self.config(text=text)


class MotorRow:
    """Строка одного мотора: положение, концевики, тормоз, кнопки движения."""

    def __init__(self, app, parent, row, motor, kind):
        self.app, self.motor, self.kind = app, motor, kind
        self.in_group = tk.BooleanVar(value=True)
        name = app.cfg["names"][motor]

        c = 0
        if kind != "x":
            ttk.Checkbutton(parent, variable=self.in_group).grid(row=row, column=c, padx=2)
        c += 1
        ttk.Label(parent, text=name, width=11, font=("Segoe UI", 10, "bold")).grid(row=row, column=c, sticky="w")
        c += 1
        self.pos = ttk.Label(parent, text="—", width=10, anchor="e", font=("Consolas", 12, "bold"))
        self.pos.grid(row=row, column=c, padx=4)
        c += 1

        ind = ttk.Frame(parent)
        ind.grid(row=row, column=c, padx=4)
        c += 1
        # концевики мотора: снять галочку — мотор ездит без упоров (наладка), база недоступна
        self.end_en = tk.BooleanVar(value=False)
        self._end_en_changed = 0.0
        ttk.Checkbutton(ind, text="конц.", variable=self.end_en, command=self._end_toggle).pack(side="left", padx=(0, 4))
        if kind == "lift":
            self.i_top = Indicator(ind, "верх")
            self.i_bot = Indicator(ind, "низ")
            self.i_brake = Indicator(ind, "тормоз", 7)
            self.i_top.pack(side="left", padx=1)
            self.i_bot.pack(side="left", padx=1)
            self.i_brake.pack(side="left", padx=1)
        else:
            self.i_end = Indicator(ind, "концевик", 8)
            self.i_end.pack(side="left", padx=1)
        self.i_state = Indicator(ind, "—", 10)
        self.i_state.pack(side="left", padx=1)

        btn = ttk.Frame(parent)
        btn.grid(row=row, column=c, padx=4)
        c += 1
        plus, minus = ("▲ вверх", "▼ вниз") if kind == "lift" else ("+", "−")
        app.move_button(btn, plus, 8, kind, lambda: mask_of([motor]), +1, single=motor).pack(side="left", padx=1)
        app.move_button(btn, minus, 8, kind, lambda: mask_of([motor]), -1, single=motor).pack(side="left", padx=1)
        ttk.Button(btn, text="База", width=6, command=self.home).pack(side="left", padx=1)
        ttk.Button(btn, text="Стоп", width=6, command=self.stop).pack(side="left", padx=1)

        go = ttk.Frame(parent)
        go.grid(row=row, column=c, padx=4)
        self.target = ttk.Entry(go, width=8)
        self.target.pack(side="left")
        ttk.Button(go, text="→ мм", width=6, command=self.goto).pack(side="left", padx=1)

    # --- команды одного мотора (M587) ---

    def goto(self):
        try:
            p = float(self.target.get().replace(",", "."))
        except ValueError:
            messagebox.showwarning("РАСК", "Введите координату в мм")
            return
        v = self.app.group_speed(self.kind)
        if v is None:
            return
        self.app.board("M587 I%d V%s" % (self.motor, fmt(v, 3)))
        self.app.board("M587 I%d P%s" % (self.motor, fmt(p, 3)))

    def _end_toggle(self):
        self._end_en_changed = time.time()
        self.app.send_end_mask()

    def home(self):
        if not self.end_en.get():
            messagebox.showwarning("РАСК", "У мотора «%s» выключены концевики — базирование невозможно."
                                   % self.app.cfg["names"][self.motor])
            return
        v = self.app.group_speed(self.kind)
        if v is None:
            return
        self.app.board("M587 I%d V%s" % (self.motor, fmt(v, 3)))
        self.app.board("M587 I%d H" % self.motor)

    def stop(self):
        self.app.board("M587 I%d S0" % self.motor)

    # --- обновление по телеметрии ---
    def update(self, st, f0):
        m = self.motor
        mm = st["pos_mm"]
        if mm and mm[m] is not None:
            txt = fmt(mm[m], 2)
        else:
            txt = "%d ш" % st["pos_steps"][m]
        if self.pos.cget("text") != txt:
            self.pos.config(text=txt)

        if not f0:
            return

        def bit(field, i=m):
            try:
                return f0[field][i] == "1"
            except IndexError:
                return False

        if self.kind == "lift":
            self.i_top.set(C_HIT if bit(F_END_MAX) else C_OFF)
            self.i_bot.set(C_HIT if bit(F_END_MIN) else C_OFF)
            b = self.app.brake_of_motor(m)
            if b is not None:
                rel = bit(F_BRAKES, b)
                self.i_brake.set(C_ON if rel else C_WARN, "отпущен" if rel else "зажат")
        else:
            self.i_end.set(C_HIT if bit(F_END_HOME) else C_OFF)

        if len(f0) > F_END_EN and time.time() - self._end_en_changed > 2.0:
            en = bit(F_END_EN)
            if self.end_en.get() != en:
                self.end_en.set(en)
        ends_off = len(f0) > F_END_EN and not bit(F_END_EN)

        if bit(F_HOMING):
            self.i_state.set(C_BLUE, "база…")
        elif bit(F_MOVING):
            self.i_state.set(C_ON, "едет")
        elif bit(F_LIMIT):
            self.i_state.set(C_HIT, "упор")
        elif bit(F_REFUSED):
            self.i_state.set(C_WARN, "тормоз!")
        elif ends_off:
            self.i_state.set(C_WARN, "без конц.")
        elif bit(F_HOMED):
            self.i_state.set(C_OFF, "в базе ✓")
        else:
            self.i_state.set(C_OFF, "нет базы")


class GroupPanel:
    """Рамка группы моторов: общие команды (M594) + строки моторов."""

    def __init__(self, app, parent, title, motors, kind):
        self.app, self.motors, self.kind = app, motors, kind
        frm = ttk.LabelFrame(parent, text=title, padding=6)
        frm.pack(fill="x", padx=6, pady=4)

        top = ttk.Frame(frm)
        top.pack(fill="x", pady=(0, 4))
        self.mode = tk.StringVar(value=app.cfg.get("mode", {}).get(kind, "jog"))
        ttk.Radiobutton(top, text="Толчок", variable=self.mode, value="jog").pack(side="left")
        ttk.Radiobutton(top, text="Шаг", variable=self.mode, value="step").pack(side="left", padx=(0, 4))
        self.step = ttk.Combobox(top, width=6, values=["0.1", "0.5", "1", "5", "10", "50", "100", "1000"])
        self.step.set(app.cfg["step"].get(kind, "1"))
        self.step.pack(side="left", padx=2)
        self.units = ttk.Combobox(top, width=5, state="readonly", values=["мм", "шаги"])
        self.units.set(app.cfg.get("units", {}).get(kind, "мм"))
        self.units.pack(side="left", padx=(0, 10))
        ttk.Label(top, text="Скорость, мм/с").pack(side="left")
        self.speed = ttk.Entry(top, width=6)
        self.speed.insert(0, fmt(app.cfg["speed"].get(kind, 2.0), 3))
        self.speed.pack(side="left", padx=(2, 10))

        if kind != "x":
            plus, minus = ("▲ Все вверх", "▼ Все вниз") if kind == "lift" else ("+ Все", "− Все")
            app.move_button(top, plus, 12, kind, self.mask, +1).pack(side="left", padx=2)
            app.move_button(top, minus, 12, kind, self.mask, -1).pack(side="left", padx=2)
            ttk.Button(top, text="База всех", command=self.group_home).pack(side="left", padx=2)
            ttk.Button(top, text="Стоп группы", command=self.group_stop).pack(side="left", padx=2)
            ttk.Label(top, text="   Все в, мм").pack(side="left")
            self.group_target = ttk.Entry(top, width=8)
            self.group_target.pack(side="left", padx=2)
            ttk.Button(top, text="→", width=3, command=self.group_goto).pack(side="left")
            ttk.Label(top, text="☑ — в группе", foreground="#777").pack(side="left", padx=6)

        rows = ttk.Frame(frm)
        rows.pack(fill="x")
        self.rows = [MotorRow(app, rows, r, m, kind) for r, m in enumerate(motors)]

    def mask(self):
        sel = [r.motor for r in self.rows if r.in_group.get()]
        if not sel:
            messagebox.showinfo("РАСК", "Ни один мотор группы не отмечен галочкой")
            return 0
        return mask_of(sel)


    def group_goto(self):
        try:
            p = float(self.group_target.get().replace(",", "."))
        except ValueError:
            messagebox.showwarning("РАСК", "Введите координату в мм")
            return
        m, v = self.mask(), self.app.group_speed(self.kind)
        if not m or v is None:
            return
        self.app.board("M594 G%d V%s P%s" % (m, fmt(v, 3), fmt(p, 3)))

    def group_home(self):
        m, v = self.mask(), self.app.group_speed(self.kind)
        if not m or v is None:
            return
        self.app.board("M594 G%d V%s H" % (m, fmt(v, 3)))

    def group_stop(self):
        self.app.board("M594 G%d T" % mask_of(self.motors))


class App:
    def __init__(self, root):
        self.root = root
        self.cfg = load_config()
        self.logq = queue.Queue()
        self.link = GatewayLink(self.log)
        self.brake_motor = [0, 1, 2, 3]
        self._prev_packets, self._prev_t = 0, time.time()
        self._jog, self._jog_after = None, None
        self._auto = bool(self.cfg.get("auto_connect", True))   # автоподключение включено
        self._connecting = False
        self._ends_reset_done = False

        root.title("РАСК — управление лифтами и аутригерами")
        root.geometry("1180x860")
        style = ttk.Style()
        try:
            style.theme_use("vista" if sys.platform == "win32" else "clam")
        except tk.TclError:
            pass
        style.configure("Stop.TButton", font=("Segoe UI", 14, "bold"), foreground="#b00000", padding=8)

        self._build_top()
        nb = ttk.Notebook(root)
        nb.pack(fill="both", expand=True)
        self.tab_ctrl = ttk.Frame(nb)
        self.tab_set = ttk.Frame(nb)
        self.tab_log = ttk.Frame(nb)
        nb.add(self.tab_ctrl, text="  Управление  ")
        nb.add(self.tab_set, text="  Настройки  ")
        nb.add(self.tab_log, text="  Журнал  ")

        self.groups = {
            "lift": GroupPanel(self, self.tab_ctrl, "Лифты (мотор 0..3)", LIFTS, "lift"),
            "outrig": GroupPanel(self, self.tab_ctrl, "Аутригеры (мотор 4..7)", OUTRIGS, "outrig"),
            "x": GroupPanel(self, self.tab_ctrl, "Ось X (мотор 8, внешний драйвер)", AXIS_X, "x"),
        }
        self._build_brakes(self.tab_ctrl)
        self._build_settings(self.tab_set)
        self._build_log(self.tab_log)

        root.protocol("WM_DELETE_WINDOW", self.on_close)
        root.bind("<Escape>", lambda e: self.stop_all())
        self.root.after(100, self.tick)
        self.root.after(300, self._auto_connect_tick)

    # ---------------- верхняя панель ----------------
    def _build_top(self):
        top = ttk.Frame(self.root, padding=6)
        top.pack(fill="x")
        ttk.Label(top, text="Шлюз").pack(side="left")
        self.e_host = ttk.Entry(top, width=12)
        self.e_host.insert(0, self.cfg["host"])
        self.e_host.pack(side="left", padx=2)
        self.e_port = ttk.Entry(top, width=6)
        self.e_port.insert(0, str(self.cfg["port"]))
        self.e_port.pack(side="left", padx=2)
        self.b_conn = ttk.Button(top, text="Отключить" if self.cfg.get("auto_connect", True) else "Подключить",
                                 width=11, command=self.toggle_connect)
        self.b_conn.pack(side="left", padx=4)
        self.l_status = tk.Label(top, text="нет связи", width=20, bg=C_OFF, relief="groove")
        self.l_status.pack(side="left", padx=6)

        ttk.Button(top, text="СТОП (Esc)", style="Stop.TButton", command=self.stop_all).pack(side="right", padx=4)
        ttk.Button(top, text="Моторы выкл", width=11, command=lambda: self.board("M587 F")).pack(side="right", padx=2)
        ttk.Button(top, text="Моторы вкл", width=10, command=lambda: self.board("M587 W")).pack(side="right", padx=2)
        ttk.Button(top, text="Конц. выкл", width=10, command=lambda: self.set_all_ends(False)).pack(side="right", padx=2)
        ttk.Button(top, text="Конц. вкл", width=9, command=lambda: self.set_all_ends(True)).pack(side="right", padx=2)

    # ---------------- тормоза ----------------
    def _build_brakes(self, parent):
        frm = ttk.LabelFrame(parent, text="Тормоза лифтов (HE0..HE3)", padding=6)
        frm.pack(fill="x", padx=6, pady=4)
        self.brake_mode = tk.IntVar(value=1)
        ttk.Radiobutton(frm, text="Авто (отпускается при движении)", variable=self.brake_mode, value=1,
                        command=lambda: self.board("M592 A1")).grid(row=0, column=0, columnspan=3, sticky="w")
        ttk.Radiobutton(frm, text="Ручной", variable=self.brake_mode, value=0,
                        command=lambda: self.board("M592 A0")).grid(row=0, column=3, columnspan=2, sticky="w")
        ttk.Button(frm, text="Зажать все", command=lambda: self.board("M592 Q")).grid(row=0, column=5, padx=6)
        self.brake_ind = []
        for b in range(BRAKES):
            col = b * 2
            ind = Indicator(frm, "Т%d —" % (b + 1), 12)
            ind.grid(row=1, column=col, columnspan=2, pady=(6, 2), padx=4)
            self.brake_ind.append(ind)
            ttk.Button(frm, text="Отпустить", width=9,
                       command=lambda b=b: self.board("M592 I%d S1" % b)).grid(row=2, column=col, padx=1)
            ttk.Button(frm, text="Зажать", width=7,
                       command=lambda b=b: self.board("M592 I%d S0" % b)).grid(row=2, column=col + 1, padx=1)
        ttk.Label(frm, text="Ручные кнопки имеют смысл в ручном режиме: в авторежиме неподвижный лифт "
                            "зажимает тормоз сам через паузу T.", foreground="#777").grid(
            row=3, column=0, columnspan=8, sticky="w", pady=(4, 0))

        raw = ttk.Frame(parent, padding=(6, 2))
        raw.pack(fill="x")
        ttk.Label(raw, text="Команда:").pack(side="left")
        self.e_raw = ttk.Entry(raw)
        self.e_raw.pack(side="left", fill="x", expand=True, padx=4)
        self.e_raw.bind("<Return>", lambda e: self.send_raw())
        ttk.Button(raw, text="Отправить", command=self.send_raw).pack(side="left")
        ttk.Label(raw, text="(без префикса — плате: num1; «main ...» — шлюзу)", foreground="#777").pack(side="left", padx=6)

    # ---------------- журнал ----------------
    def _build_log(self, parent):
        self.txt = tk.Text(parent, height=20, font=("Consolas", 9), state="disabled", wrap="none")
        sb = ttk.Scrollbar(parent, command=self.txt.yview)
        self.txt.config(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y")
        self.txt.pack(fill="both", expand=True)
        self.txt.tag_config("err", foreground="#c00000")

    def log(self, msg, err=False):
        self.logq.put((time.strftime("%H:%M:%S "), msg, err))

    def _flush_log(self):
        n = 0
        while not self.logq.empty() and n < 200:
            ts, msg, err = self.logq.get_nowait()
            self.txt.config(state="normal")
            self.txt.insert("end", ts + msg + "\n", "err" if err else ())
            if int(self.txt.index("end-1c").split(".")[0]) > 3000:
                self.txt.delete("1.0", "500.0")
            self.txt.see("end")
            self.txt.config(state="disabled")
            n += 1
            if err:
                self.l_status.config(text=msg[:40])

    # ---------------- настройки (settings_printer.json шлюза) ----------------
    MOTOR_FIELDS = [
        # ключ json, заголовок, тип, ширина
        ("steps_per_mm1", "шаг/мм", int, 7),
        ("motor_dir1", "напр. D (1/-1)", int, 5),
        ("home_dir1", "база K (1/-1)", int, 5),
        ("end_inv1", "инв. конц. E", int, 4),
        ("end_swap1", "MIN↔MAX G", int, 4),
        ("end_enable1", "конц. вкл", int, 4),
        ("v_def1", "скор. V", float, 6),
        ("a_max1", "ускор. A", float, 6),
        ("soft_en1", "мягк. Z", int, 4),
        ("soft_min_pos1", "мин, шаги", int, 9),
        ("soft_max_pos1", "макс, шаги", int, 9),
    ]
    # значения по умолчанию — как в SettingsString.fill_missing() шлюза
    MOTOR_DEFAULTS = {"steps_per_mm1": 100, "motor_dir1": 1, "home_dir1": 1, "end_inv1": 0, "end_swap1": 0, "end_enable1": 0,
                      "v_def1": 2.0, "a_max1": 2.0, "soft_en1": 0, "soft_min_pos1": 0, "soft_max_pos1": 100000}
    BRAKE_DEFAULTS = {"brake_auto": 1, "brake_release_level": 1, "brake_on_delay_ms": 200,
                      "brake_off_delay_ms": 300, "end_debounce_ms": 20, "group_stop_on_limit": 1}

    BRAKE_FIELDS = [
        ("brake_auto", "Авторежим тормозов (1/0)", int),
        ("brake_release_level", "Уровень HEx «тормоз отпущен» (1/0)", int),
        ("brake_on_delay_ms", "Пауза после отпускания до движения, мс", int),
        ("brake_off_delay_ms", "Пауза после остановки до зажатия, мс", int),
        ("end_debounce_ms", "Антидребезг концевиков, мс", int),
        ("group_stop_on_limit", "Концевик останавливает всю группу (1/0)", int),
    ]

    def _build_settings(self, parent):
        top = ttk.Frame(parent, padding=6)
        top.pack(fill="x")
        ttk.Label(top, text="Файл настроек шлюза:").pack(side="left")
        self.e_json = ttk.Entry(top, width=60)
        self.e_json.insert(0, self.cfg["settings_json"])
        self.e_json.pack(side="left", padx=4)
        ttk.Button(top, text="…", width=3, command=self.browse_json).pack(side="left")
        ttk.Button(top, text="Загрузить", command=self.load_json).pack(side="left", padx=4)
        ttk.Button(top, text="Сохранить и применить", command=self.save_json).pack(side="left", padx=4)

        tbl = ttk.LabelFrame(parent, text="Моторы (значения уходят на плату командой M587 при применении)", padding=6)
        tbl.pack(fill="x", padx=6, pady=4)
        ttk.Label(tbl, text="Мотор").grid(row=0, column=0, sticky="w")
        for c, (_, title, _, _) in enumerate(self.MOTOR_FIELDS):
            ttk.Label(tbl, text=title).grid(row=0, column=c + 1, padx=2)
        self.set_entries = {}
        for m in range(N_MOTORS):
            ttk.Label(tbl, text="%d  %s" % (m, self.cfg["names"][m])).grid(row=m + 1, column=0, sticky="w")
            for c, (key, _, _, w) in enumerate(self.MOTOR_FIELDS):
                e = ttk.Entry(tbl, width=w, justify="right")
                e.grid(row=m + 1, column=c + 1, padx=2, pady=1)
                self.set_entries[(key, m)] = e

        br = ttk.LabelFrame(parent, text="Тормоза и концевики (M592)", padding=6)
        br.pack(fill="x", padx=6, pady=4)
        for r, (key, title, _) in enumerate(self.BRAKE_FIELDS):
            ttk.Label(br, text=title).grid(row=r, column=0, sticky="w")
            e = ttk.Entry(br, width=8, justify="right")
            e.grid(row=r, column=1, padx=4, pady=1)
            self.set_entries[(key, None)] = e
        ttk.Label(br, text="Тормоз → мотор (через пробел, 4 числа)").grid(row=len(self.BRAKE_FIELDS), column=0, sticky="w")
        self.e_brake_motor = ttk.Entry(br, width=12)
        self.e_brake_motor.grid(row=len(self.BRAKE_FIELDS), column=1, padx=4, sticky="w")

        hint = ("Порядок наладки: 1) для каждого лифта подобрать D так, чтобы «▲ вверх» поднимал лифт;\n"
                "2) нажать рукой концевики и проверить индикаторы (если горят без нажатия — E = 1);\n"
                "3) K: 1 — база в «+», -1 — в «−». У аутригеров и X концевик должен стоять со стороны базы;\n"
                "4) скорость V — мм/с, ускорение A — мм/с² (торможения в прошивке нет: остановка сразу);\n"
                "5) «конц. вкл» = 0 — концевики мотора не останавливают его (наладка без концевиков), база запрещена.\n"
                "   Галочка «конц.» на вкладке «Управление» меняет это сразу, до перезапуска шлюза.\n"
                "После «Сохранить и применить» шлюз перечитывает файл (main M614) и шлёт настройки на плату.")
        ttk.Label(parent, text=hint, foreground="#555", justify="left", padding=8).pack(fill="x")
        if os.path.exists(self.json_path()):
            self.load_json(quiet=True)

    def json_path(self):
        p = self.e_json.get().strip()
        return p if os.path.isabs(p) else os.path.join(APP_DIR, p)

    def browse_json(self):
        p = filedialog.askopenfilename(title="settings_printer.json шлюза",
                                       filetypes=[("JSON", "*.json"), ("Все файлы", "*.*")])
        if p:
            self.e_json.delete(0, "end")
            self.e_json.insert(0, p)
            self.load_json()

    def load_json(self, quiet=False):
        try:
            with open(self.json_path(), encoding="utf-8-sig") as f:
                self.settings = json.load(f)
        except (OSError, ValueError) as e:
            if not quiet:
                messagebox.showerror("РАСК", "Не удалось прочитать файл настроек:\n%s" % e)
            return
        st = self.settings
        for (key, m), e in self.set_entries.items():
            e.delete(0, "end")
            if m is None:
                v = st.get(key, self.BRAKE_DEFAULTS.get(key, ""))
            else:
                arr = st.get(key) or []
                v = arr[m] if m < len(arr) else self.MOTOR_DEFAULTS[key]   # старый файл на 8 моторов
            e.insert(0, str(v))
        bm = st.get("brake_motor") or [0, 1, 2, 3]
        self.brake_motor = list(bm)[:4]
        self.e_brake_motor.delete(0, "end")
        self.e_brake_motor.insert(0, " ".join(str(x) for x in self.brake_motor))
        if not quiet:
            self.log("настройки загружены: " + self.json_path())

    def save_json(self):
        if not hasattr(self, "settings"):
            self.settings = {}
        st = self.settings
        try:
            for key, _, typ, _ in self.MOTOR_FIELDS:
                arr = list(st.get(key) or [])
                while len(arr) < N_MOTORS:
                    arr.append(self.MOTOR_DEFAULTS[key])
                for m in range(N_MOTORS):
                    txt = self.set_entries[(key, m)].get().strip().replace(",", ".")
                    if txt != "":
                        arr[m] = typ(float(txt)) if typ is int else typ(txt)
                    if key in ("end_inv1", "end_swap1", "end_enable1", "soft_en1") and arr[m] not in (0, 1):
                        raise ValueError("%s мотора %d: только 0 или 1" % (key, m))
                    if key in ("motor_dir1", "home_dir1") and arr[m] not in (1, -1):
                        raise ValueError("%s мотора %d: только 1 или -1" % (key, m))
                    if key == "steps_per_mm1" and arr[m] <= 0:
                        raise ValueError("шаг/мм мотора %d должен быть > 0" % m)
                st[key] = arr
            for key, _, typ in self.BRAKE_FIELDS:
                txt = self.set_entries[(key, None)].get().strip()
                st[key] = typ(float(txt)) if txt != "" else st.get(key, self.BRAKE_DEFAULTS[key])
            bm = [int(x) for x in self.e_brake_motor.get().split()]
            if len(bm) != 4 or any(x < -1 or x >= N_MOTORS for x in bm):
                raise ValueError("тормоз → мотор: нужно 4 числа от 0 до 8 (-1 — тормоз не используется)")
            st["brake_motor"] = bm
            self.brake_motor = bm
            st["motors_count1"] = max(int(st.get("motors_count1", 0) or 0), N_MOTORS)
        except ValueError as e:
            messagebox.showerror("РАСК", "Ошибка в значении: %s" % e)
            return
        path = self.json_path()
        try:
            os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
            tmp = path + ".tmp"
            with open(tmp, "w", encoding="utf-8") as f:
                json.dump(st, f, ensure_ascii=False, indent=2)
            os.replace(tmp, path)
        except OSError as e:
            messagebox.showerror("РАСК", "Не удалось записать файл:\n%s" % e)
            return
        self.log("настройки сохранены: " + path)
        self.gateway("M614")       # шлюз перечитает файл и отправит настройки на плату

    # ---------------- команды ----------------
    def board(self, cmd):
        return self.link.send("num1 " + cmd)

    def gateway(self, cmd):
        return self.link.send("main " + cmd)

    def send_raw(self):
        line = self.e_raw.get().strip()
        if not line:
            return
        if not (line.startswith("num1") or line.startswith("main")):
            line = "num1 " + line
        self.link.send(line)

    def send_end_mask(self):
        m = 0
        for g in self.groups.values():
            for r in g.rows:
                if r.end_en.get():
                    m |= 1 << r.motor
        self.board("M592 E%d" % m)

    def stop_all(self):
        self.jog_release()
        self.board("M589 S")

    # ---------------- кнопки движения: толчок (пока нажата) или шаг ----------------
    JOG_KEEPALIVE_MS = 100     # повтор M595; сторожевой таймер платы — 400 мс

    def move_button(self, parent, text, width, kind, get_mask, sign, single=None):
        b = ttk.Button(parent, text=text, width=width)
        b.bind("<ButtonPress-1>", lambda e: self.move_press(kind, get_mask, sign, single))
        b.bind("<ButtonRelease-1>", lambda e: self.jog_release())
        return b

    def move_press(self, kind, get_mask, sign, single):
        g = self.groups[kind]
        v = self.group_speed(kind)
        if v is None:
            return
        if g.mode.get() == "jog":
            m = get_mask()
            if not m:
                return
            self.jog_release()
            self._jog = (m, sign, single)
            if self.cfg.get("jog_watchdog"):
                self.board("M595 G%d D%d S V%s" % (m, sign, fmt(v, 3)))
                self._jog_after = self.root.after(self.JOG_KEEPALIVE_MS, self._jog_keepalive)
            elif single is not None:            # как Jog() в BTP: скорость, затем ход ±10000 мм
                self.board("M587 I%d V%s" % (single, fmt(v, 3)))
                self.board("M587 I%d S%d" % (single, sign * JOG_DIST_MM))
            else:                               # группа: общий старт (M594)
                self.board("M594 G%d V%s S%d" % (m, fmt(v, 3), sign * JOG_DIST_MM))
            return
        # шаг: фиксированное перемещение в мм или шагах
        step = self.group_step(kind)
        if step is None:
            return
        steps = g.units.get() == "шаги"
        d = ("%d L" % round(sign * step)) if steps else fmt(sign * step, 3)
        if single is not None:
            self.board("M587 I%d V%s" % (single, fmt(v, 3)))
            self.board("M587 I%d S%s" % (single, d))
        else:
            m = get_mask()
            if m:
                self.board("M594 G%d V%s S%s" % (m, fmt(v, 3), d))

    def _jog_keepalive(self):
        self._jog_after = None
        if not self._jog:
            return
        m, sign, _ = self._jog
        self.board("M595 G%d D%d" % (m, sign))      # без S — только продлить таймер
        self._jog_after = self.root.after(self.JOG_KEEPALIVE_MS, self._jog_keepalive)

    def jog_release(self):
        if self._jog_after:
            self.root.after_cancel(self._jog_after)
            self._jog_after = None
        if self._jog:
            m, _, single = self._jog
            self._jog = None
            if self.cfg.get("jog_watchdog"):
                self.board("M595 G%d T" % m)
            elif single is not None:            # как Kill() в BTP
                self.board("M587 I%d S0" % single)
            else:
                self.board("M594 G%d T" % m)

    def brake_of_motor(self, m):
        for b, mm in enumerate(self.brake_motor):
            if mm == m:
                return b
        return None

    def group_step(self, kind):
        try:
            v = float(self.groups[kind].step.get().replace(",", "."))
            if v <= 0:
                raise ValueError
            return v
        except ValueError:
            messagebox.showwarning("РАСК", "Шаг должен быть положительным числом")
            return None

    def group_speed(self, kind):
        try:
            v = float(self.groups[kind].speed.get().replace(",", "."))
            if v <= 0:
                raise ValueError
            return v
        except ValueError:
            messagebox.showwarning("РАСК", "Скорость должна быть положительным числом (мм/с)")
            return None

    def toggle_connect(self):
        if self.link.connected or self._auto:
            # «Отключить»: разорвать связь и не переподключаться, пока не нажмут «Подключить»
            self._auto = False
            self.link.disconnect()
            self.b_conn.config(text="Подключить")
            self.log("отключено от шлюза")
            return
        self._auto = True
        self.b_conn.config(text="Отключить")
        self._try_connect(manual=True)

    def _try_connect(self, manual=False):
        """Попытка подключения в отдельном потоке, чтобы окно не зависало."""
        if self._connecting or self.link.connected:
            return
        self._connecting = True
        host = self.e_host.get().strip()
        try:
            port = int(self.e_port.get())
        except ValueError:
            self._connecting = False
            self.log("неверный порт шлюза", err=True)
            return

        def worker():
            err = None
            try:
                self.link.connect(host, port)
            except OSError as e:
                err = e
            self.root.after(0, lambda: self._connect_done(host, port, err, manual))

        threading.Thread(target=worker, daemon=True).start()

    def _connect_done(self, host, port, err, manual):
        self._connecting = False
        if err is None:
            self.log("подключено к шлюзу %s:%s" % (host, port))
            self.b_conn.config(text="Отключить")
            if not self._auto:                  # пока подключались, нажали «Отключить»
                self.link.disconnect()
                return
            if self.cfg.get("ends_off_on_start", True) and not self._ends_reset_done:
                self._ends_reset_done = True
                self.set_all_ends(False)
                self.log("учёт концевиков выключен у всех моторов (включается галочками «конц.»)")
        elif manual:
            self.log("не удалось подключиться: %s" % err, err=True)
            messagebox.showerror("РАСК", "Не удалось подключиться к шлюзу:\n%s\n\n"
                                 "Запущен ли tcp_to_udp_rask? Интерфейс будет пробовать подключиться сам." % err)

    def _auto_connect_tick(self):
        if self._auto and not self.link.connected:
            self._try_connect()
        self.root.after(2000, self._auto_connect_tick)

    def set_all_ends(self, on):
        """Галочки «конц.» у всех моторов + одна команда плате."""
        now = time.time()
        for g in self.groups.values():
            for r in g.rows:
                r.end_en.set(on)
                r._end_en_changed = now
        self.send_end_mask()

    # ---------------- обновление ----------------
    def tick(self):
        self._flush_log()
        st = self.link.snapshot()
        now = time.time()
        if now - self._prev_t >= 1.0:
            rate = (self.link.packets - self._prev_packets) / (now - self._prev_t)
            self._prev_packets, self._prev_t = self.link.packets, now
            if not self.link.connected:
                self.l_status.config(text="нет связи — переподключение…" if self._auto else "нет связи со шлюзом",
                                     bg=C_WARN if self._auto else C_OFF)
                self.b_conn.config(text="Отключить" if self._auto else "Подключить")
            elif st["age"] is None or st["age"] > 1.0:
                self.l_status.config(text="шлюз есть, плата молчит", bg=C_WARN)
            else:
                self.l_status.config(text="связь: %d пак/с" % rate, bg=C_ON)

        f0 = st["frame0"]
        for g in self.groups.values():
            for r in g.rows:
                r.update(st, f0)
        if f0:
            for b, ind in enumerate(self.brake_ind):
                try:
                    rel = f0[F_BRAKES][b] == "1"
                except IndexError:
                    continue
                m = self.brake_motor[b] if b < len(self.brake_motor) else -1
                ind.set(C_ON if rel else C_WARN, "Т%d %s %s" % (b + 1, "отпущен" if rel else "зажат",
                                                               ("(м%d)" % m) if m >= 0 else ""))
            try:
                auto = f0[F_BRAKE_MODE][0] == "1"
                if self.brake_mode.get() != (1 if auto else 0):
                    self.brake_mode.set(1 if auto else 0)
            except IndexError:
                pass
        self.root.after(100, self.tick)

    def on_close(self):
        self.cfg["host"] = self.e_host.get().strip()
        try:
            self.cfg["port"] = int(self.e_port.get())
        except ValueError:
            pass
        self.cfg["settings_json"] = self.e_json.get().strip()
        self.cfg.setdefault("auto_connect", True)
        self.cfg.setdefault("ends_off_on_start", True)
        self.cfg.setdefault("mode", {})
        self.cfg.setdefault("units", {})
        for k, g in self.groups.items():
            self.cfg["step"][k] = g.step.get()
            self.cfg["mode"][k] = g.mode.get()
            self.cfg["units"][k] = g.units.get()
            try:
                self.cfg["speed"][k] = float(g.speed.get().replace(",", "."))
            except ValueError:
                pass
        save_config(self.cfg)
        self.link.disconnect()
        self.root.destroy()


def main():
    root = tk.Tk()
    App(root)
    root.mainloop()


if __name__ == "__main__":
    main()