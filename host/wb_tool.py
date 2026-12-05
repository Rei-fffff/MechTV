#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""机械扫描电视 · 白平衡 / 亮度调节工具（独立程序，不依赖主上位机）

为什么单独做一个
----------------
主上位机是"放内容"的，调色需要的是"反复试 + 立刻看到三路占空比"，
两件事的界面节奏完全不同，混在一起两边都不好用。

它到底在改什么（固件 scan.c 的公式，这里一字不差地复刻）
--------------------------------------------------------
    l    = lv × gain/100        ← 全局亮度增益 g<n>
    l    = l × wb/1000          ← 每通道白平衡 W<r>,<g>,<b>
    l    = min(l, 15)           ← 钳到 15 级
    占空比 = l / 15             ← 亮度 ∝ (per − CCR)，所以占空比就是亮度

默认 R1000/G400/B267、gain=100 时，白场（lv=15）三路是：

    R: 15×1000/1000 = 15 → 100%    ← 已经顶满，这就是亮度的天花板
    G: 15× 400/1000 =  6 →  40%
    B: 15× 267/1000 =  4 →  27%

所以"太暗"通常不是调错了：**红色先到 100%**。想更亮只能
  ① 抬高 G/B（白光会偏冷/偏绿），或
  ② 抬 gain（同样会让 G/B 先顶满，最后三路全 100% = 接近旁路白光）。

界面上的"顶满"提示就是干这个用的：一眼看出哪一路已经没余量了。

用法
----
    python wb_tool.py

  · 先断开主上位机（它连着 COM11 时这个工具打不开串口）；
  · 连接 → 拖滑条 → 板子立刻变；调到满意后把命令抄走（默认值写死在固件里）。
  · 只发 W / g / p / L 四类命令，绝不动电机和图像。
"""
import json
import os
import re
import sys
import time

import serial
import serial.tools.list_ports
from PyQt5 import QtCore, QtGui, QtWidgets

# ---- 与固件 scan.h 同步的常量 ----
LV_MAX = 15
WB_MAX = 1000
GAIN_MIN, GAIN_MAX = 10, 400
WB_DEF = (1000, 925, 700)      # 必须与固件 SCAN_WB_DEF_R/G/B 保持一致（P2H-v13 二次标定）
GAIN_DEF = 100
BAUD = 921600                  # 走 CDC，这个值只是占位

CFG_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "wb_last.json")


def eff_level(lv, gain, wb):
    """复刻固件 scan_level()：整数截断，钳到 15。"""
    if lv == 0:
        return 0
    l = (lv * gain) // 100
    l = (l * wb) // 1000
    return min(l, LV_MAX)


def duty(lv, gain, wb):
    return eff_level(lv, gain, wb) / float(LV_MAX)


class WbTool(QtWidgets.QWidget):

    def __init__(self):
        super(WbTool, self).__init__()
        self.setWindowTitle("白平衡 / 亮度调节 —— 只发改色命令")
        self.ser = None
        self.q = []                 # 待发命令
        self.t_last_send = 0.0
        self._sync_from_board = False
        # L 锁定：鼓不转时像素引擎是黑场（s_blank=1），只有 L 能强制点亮。
        # 这里记住"当前要压住的 L 命令"，每次改 W/g 都重发一次（见 flush 的顺序说明）。
        self.hold = "L15,15,15"
        self._build_ui()
        self.load_cfg()

        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(40)

    # ------------------------------------------------------------------ 界面
    def _build_ui(self):
        self.setStyleSheet("QLabel{font-size:13px} QGroupBox{font-weight:bold}")

        # --- 连接 ---
        top = QtWidgets.QHBoxLayout()
        self.cmb = QtWidgets.QComboBox()
        self.refresh_ports()
        self.btn_link = QtWidgets.QPushButton("连接")
        self.btn_link.clicked.connect(self.toggle_link)
        btn_refresh = QtWidgets.QPushButton("刷新")
        btn_refresh.clicked.connect(self.refresh_ports)
        self.btn_read = QtWidgets.QPushButton("从板子读回")
        self.btn_read.clicked.connect(self.read_back)
        top.addWidget(QtWidgets.QLabel("串口"))
        top.addWidget(self.cmb, 1)
        top.addWidget(btn_refresh)
        top.addWidget(self.btn_link)
        top.addWidget(self.btn_read)

        # --- 三个通道 + 增益 ---
        box = QtWidgets.QGroupBox("白平衡（‰）与亮度增益")
        grid = QtWidgets.QGridLayout(box)
        self.sld = {}
        self.spn = {}
        rows = [("R", 0), ("G", 1), ("B", 2)]
        for name, ch in rows:
            s = QtWidgets.QSlider(QtCore.Qt.Horizontal)
            s.setRange(0, WB_MAX)
            s.setValue(WB_DEF[ch])
            s.valueChanged.connect(self.on_changed)
            sp = QtWidgets.QSpinBox()
            sp.setRange(0, WB_MAX)
            sp.setValue(WB_DEF[ch])
            sp.valueChanged.connect(lambda v, n=name: self.on_spin(n, v))
            grid.addWidget(QtWidgets.QLabel(name), ch, 0)
            grid.addWidget(s, ch, 1)
            grid.addWidget(sp, ch, 2)
            self.sld[name] = s
            self.spn[name] = sp

        g = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        g.setRange(GAIN_MIN, GAIN_MAX)
        g.setValue(GAIN_DEF)
        g.valueChanged.connect(self.on_changed)
        gs = QtWidgets.QSpinBox()
        gs.setRange(GAIN_MIN, GAIN_MAX)
        gs.setValue(GAIN_DEF)
        gs.valueChanged.connect(lambda v: self.on_spin("gain", v))
        grid.addWidget(QtWidgets.QLabel("增益"), 3, 0)
        grid.addWidget(g, 3, 1)
        grid.addWidget(gs, 3, 2)
        self.sld["gain"] = g
        self.spn["gain"] = gs

        # --- 计算结果 ---
        box2 = QtWidgets.QGroupBox("白场（lv=15）实际占空比")
        v = QtWidgets.QVBoxLayout(box2)
        self.bar = {}
        self.lbl_bar = {}
        for name in ("R", "G", "B"):
            h = QtWidgets.QHBoxLayout()
            lab = QtWidgets.QLabel(name)
            lab.setFixedWidth(16)
            pb = QtWidgets.QProgressBar()
            pb.setRange(0, 100)
            pb.setTextVisible(False)
            pb.setFixedHeight(18)
            txt = QtWidgets.QLabel("—")
            txt.setFixedWidth(120)
            h.addWidget(lab)
            h.addWidget(pb, 1)
            h.addWidget(txt)
            v.addLayout(h)
            self.bar[name] = pb
            self.lbl_bar[name] = txt

        self.swatch = QtWidgets.QLabel()
        self.swatch.setFixedHeight(46)
        self.swatch.setAlignment(QtCore.Qt.AlignCenter)
        v.addWidget(self.swatch)
        self.lbl_info = QtWidgets.QLabel("—")
        self.lbl_info.setWordWrap(True)
        v.addWidget(self.lbl_info)

        # --- 测试图案 ---
        box3 = QtWidgets.QGroupBox("测试图案 / 单通道（L 会强制压住三路）")
        h = QtWidgets.QHBoxLayout(box3)
        for text, cmd in (("全白 p1", "p1"), ("棋盘 p5", "p5"),
                          ("灰阶 p4", "p4"), ("色条 p0", "p0")):
            b = QtWidgets.QPushButton(text)
            b.clicked.connect(lambda _=False, c=cmd: self.show_pattern(c))
            h.addWidget(b)
        h.addSpacing(12)
        for text, cmd in (("全亮 L15", "L15,15,15"), ("只红", "L15,0,0"),
                          ("只绿", "L0,15,0"), ("只蓝", "L0,0,15"),
                          ("全灭 L0", "L0,0,0"), ("交回画面 L", "L")):
            b = QtWidgets.QPushButton(text)
            b.clicked.connect(lambda _=False, c=cmd: self.set_hold(c))
            h.addWidget(b)

        # --- 预设 ---
        box5 = QtWidgets.QGroupBox("一键预设")
        h5 = QtWidgets.QHBoxLayout(box5)
        b1 = QtWidgets.QPushButton("标定值（1000/925/700, g100）")
        b1.clicked.connect(lambda: self.preset(1000, 925, 700, 100))
        b2 = QtWidgets.QPushButton("亮度优先（三路全开, g100）")
        b2.clicked.connect(lambda: self.preset(1000, 1000, 1000, 100))
        b3 = QtWidgets.QPushButton("偏红保守（1000/860/620, g100）")
        b3.clicked.connect(lambda: self.preset(1000, 860, 620, 100))
        for b in (b1, b2, b3):
            h5.addWidget(b)

        # --- 命令 / 日志 ---
        box4 = QtWidgets.QGroupBox("等价命令（可抄进固件默认值或主上位机命令框）")
        v4 = QtWidgets.QVBoxLayout(box4)
        h4 = QtWidgets.QHBoxLayout()
        self.ed_cmd = QtWidgets.QLineEdit()
        self.ed_cmd.setReadOnly(True)
        btn_copy = QtWidgets.QPushButton("复制")
        btn_copy.clicked.connect(self.copy_cmd)
        btn_save = QtWidgets.QPushButton("保存配置")
        btn_save.clicked.connect(self.save_cfg)
        h4.addWidget(self.ed_cmd, 1)
        h4.addWidget(btn_copy)
        h4.addWidget(btn_save)
        v4.addLayout(h4)

        self.log_box = QtWidgets.QPlainTextEdit()
        self.log_box.setReadOnly(True)
        self.log_box.setMaximumBlockCount(300)
        self.log_box.setFixedHeight(110)

        lay = QtWidgets.QVBoxLayout(self)
        lay.addLayout(top)
        lay.addWidget(box)
        lay.addWidget(box2)
        lay.addWidget(box3)
        lay.addWidget(box5)
        lay.addWidget(box4)
        lay.addWidget(self.log_box)
        self.setMinimumWidth(720)
        self.update_calc()

    # ------------------------------------------------------------------ 串口
    def refresh_ports(self):
        cur = self.cmb.currentData() if self.cmb.count() else None
        self.cmb.clear()
        for p in serial.tools.list_ports.comports():
            tag = "  ★板子" if (p.vid == 0x0483 and p.pid == 0x5740) else ""
            self.cmb.addItem("%s %s%s" % (p.device, p.description or "", tag), p.device)
            if p.vid == 0x0483 and p.pid == 0x5740:
                self.cmb.setCurrentIndex(self.cmb.count() - 1)
        if cur:
            for i in range(self.cmb.count()):
                if self.cmb.itemData(i) == cur:
                    self.cmb.setCurrentIndex(i)
                    break

    def toggle_link(self):
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
            self.btn_link.setText("连接")
            self.log("已断开")
            return
        dev = self.cmb.currentData()
        if not dev:
            QtWidgets.QMessageBox.warning(self, "提示", "没有可用串口")
            return
        try:
            self.ser = serial.Serial(dev, BAUD, timeout=0, write_timeout=0.2)
        except Exception as e:
            QtWidgets.QMessageBox.critical(
                self, "打开失败",
                "%s\n\n如果主上位机正连着，请先在那里点“断开”。" % e)
            return
        self.btn_link.setText("断开")
        self.log("已连接 " + dev)
        self.log("提示：鼓不转时像素引擎是黑场，靠 L 强制点亮（已自动发 %s）" % (self.hold or "无"))
        # 【顺序很重要】先读回板子的真实 wb，同步到滑条，再下发点亮；
        # 反过来会把板子上的标定值覆盖成界面里的旧值（这个坑真踩过）。
        QtCore.QTimer.singleShot(150, self.read_back)
        QtCore.QTimer.singleShot(650, self._kick)

    def _kick(self):
        """连上就把灯点亮，否则拖滑条看不出任何变化。"""
        r, g, b, gain = self.values()
        self.send("g%d" % gain)
        self.send("W%d,%d,%d" % (r, g, b))
        if self.hold:
            self.send(self.hold)

    def send(self, text):
        if self.ser is None:
            return
        self.q.append((text + "\n").encode("ascii", "ignore"))

    def flush(self):
        """【顺序很重要】先 g（改增益+重建表）→ 再 W（改白平衡，会重算 L 锁定的三路）
        → 最后 L（按最终的表把三路压死）。

        反过来会出错：固件里改 g 只重建 LUT、**不会回头改 L 压着的三个 CCR**，
        所以 L 必须在 g 和 W 之后重发，否则拖增益滑条看不到任何变化。
        """
        if self.ser is None or not self.q:
            return
        now = time.time()
        if now - self.t_last_send < 0.12:      # 12 条/秒，拖滑条也不会淹掉串口
            return
        self.t_last_send = now
        last_w = None
        last_g = None
        last_l = None
        rest = []
        for b in self.q:
            if b.startswith(b"W"):
                last_w = b
            elif b.startswith(b"g"):
                last_g = b
            elif b.startswith(b"L"):
                last_l = b            # L 也是幂等的：只留最后一条，别拖一次发一次
            else:
                rest.append(b)
        self.q = []
        try:
            if last_g:
                self.ser.write(last_g)
            if last_w:
                self.ser.write(last_w)
            if last_l:
                self.ser.write(last_l)
            for b in rest:                      # 其它命令（p 等）放在最后
                self.ser.write(b)
        except Exception as e:
            self.log("写失败：%s" % e)

    def tick(self):
        self.flush()
        if self.ser is None:
            return
        try:
            n = self.ser.in_waiting
            if n:
                data = self.ser.read(n).decode("utf-8", "replace")
                for line in data.replace("\r", "\n").split("\n"):
                    line = line.strip()
                    if not line:
                        continue
                    if line.startswith("[P2H]"):
                        self.log(line)
                        m = re.search(r"wb=(\d+)/(\d+)/(\d+)", line)
                        if m:
                            self.apply_from_board(tuple(int(x) for x in m.groups()))
        except Exception as e:
            self.log("读失败：%s" % e)

    def read_back(self):
        self.send("W")

    def apply_from_board(self, wb):
        """把板子报的 wb 同步到滑条（不反过来触发下发）。"""
        self._sync_from_board = True
        try:
            for name, v in zip(("R", "G", "B"), wb):
                self.sld[name].setValue(v)
                self.spn[name].setValue(v)
        finally:
            self._sync_from_board = False

    # ------------------------------------------------------------------ 交互
    def on_spin(self, name, v):
        if self._sync_from_board:
            return
        self._sync_from_board = True
        try:
            self.sld[name].setValue(v)
        finally:
            self._sync_from_board = False
        self.on_changed()

    def values(self):
        return (self.sld["R"].value(), self.sld["G"].value(),
                self.sld["B"].value(), self.sld["gain"].value())

    def preset(self, r, g, b, gain):
        """一键套用一组值（仍走滑条，所以节流/读回逻辑都照样生效）。"""
        self._sync_from_board = True
        try:
            for name, v in (("R", r), ("G", g), ("B", b)):
                self.sld[name].setValue(v)
                self.spn[name].setValue(v)
            self.sld["gain"].setValue(gain)
            self.spn["gain"].setValue(gain)
        finally:
            self._sync_from_board = False
        self.on_changed()
        self.log("预设：W%d,%d,%d  g%d" % (r, g, b, gain))

    def set_hold(self, cmd):
        """切换"强制点亮"的目标。hold=None 表示交回图案/帧。"""
        self.hold = None if cmd == "L" else cmd
        self.send(cmd)
        self.log("锁定：" + (cmd if self.hold else "已交回画面/帧（需要鼓转起来才有索引）"))

    def show_pattern(self, cmd):
        """看图案必须先放开 L，否则图案会被 L 压住看不到。"""
        if self.hold:
            self.hold = None
            self.send("L")
        self.send(cmd)
        self.log("图案 %s（鼓不转时是黑场：需要索引脉冲）" % cmd)

    def on_changed(self):
        self.update_calc()
        if self._sync_from_board:
            return
        r, g, b, gain = self.values()
        self.send("g%d" % gain)                 # 先增益
        self.send("W%d,%d,%d" % (r, g, b))      # 再白平衡
        if self.hold:
            self.send(self.hold)                # 最后重发 L（否则增益不生效、或整屏黑）

    def update_calc(self):
        r, g, b, gain = self.values()
        duty_v = {"R": duty(LV_MAX, gain, r),
                  "G": duty(LV_MAX, gain, g),
                  "B": duty(LV_MAX, gain, b)}
        for name in ("R", "G", "B"):
            pct = int(round(duty_v[name] * 100))
            self.bar[name].setValue(pct)
            self.lbl_bar[name].setText("%d%%  (lv=%d)" % (
                pct, eff_level(LV_MAX, gain, r if name == "R" else (g if name == "G" else b))))

        # 色块：按三路占空比直接画
        col = QtGui.QColor(int(duty_v["R"] * 255), int(duty_v["G"] * 255),
                           int(duty_v["B"] * 255))
        self.swatch.setStyleSheet(
            "background: rgb(%d,%d,%d); color: %s; border:1px solid #555"
            % (col.red(), col.green(), col.blue(),
               "#000" if col.lightness() > 110 else "#fff"))
        self.swatch.setText("白场混光近似")

        rel = sum(duty_v.values()) / (3.0 * 1.0)
        perf = (0.2126 * duty_v["R"] + 0.7152 * duty_v["G"] + 0.0722 * duty_v["B"])
        tips = []
        for name, wb in (("R", r), ("G", g), ("B", b)):
            if duty_v[name] >= 0.995:
                tips.append("%s 已顶满" % name)
        note = "；".join(tips) if tips else "还有余量"
        self.lbl_info.setText(
            "线性光通量 %.0f%%（相对三路全满）   感知亮度 %.0f%%   · %s"
            % (rel * 100, perf * 100 / 0.997, note))

        self.ed_cmd.setText("W%d,%d,%d   g%d" % (r, g, b, gain))

    def copy_cmd(self):
        QtWidgets.QApplication.clipboard().setText(self.ed_cmd.text())
        self.log("已复制：" + self.ed_cmd.text())

    # ------------------------------------------------------------------ 配置
    def save_cfg(self):
        r, g, b, gain = self.values()
        try:
            with open(CFG_PATH, "w", encoding="utf-8") as f:
                json.dump({"r": r, "g": g, "b": b, "gain": gain}, f)
            self.log("已保存到 " + CFG_PATH)
        except Exception as e:
            self.log("保存失败：%s" % e)

    def load_cfg(self):
        try:
            with open(CFG_PATH, encoding="utf-8") as f:
                d = json.load(f)
        except Exception:
            return
        self._sync_from_board = True
        try:
            for name in ("R", "G", "B"):
                self.sld[name].setValue(int(d.get(name.lower(), 0)))
                self.spn[name].setValue(int(d.get(name.lower(), 0)))
            self.sld["gain"].setValue(int(d.get("gain", GAIN_DEF)))
            self.spn["gain"].setValue(int(d.get("gain", GAIN_DEF)))
        finally:
            self._sync_from_board = False
        self.update_calc()

    def log(self, s):
        self.log_box.appendPlainText(s)

    def closeEvent(self, ev):
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
        ev.accept()


def main():
    app = QtWidgets.QApplication(sys.argv)
    app.setStyle("Fusion")
    w = WbTool()
    w.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
