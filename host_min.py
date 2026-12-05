# -*- coding: utf-8 -*-
"""
机械扫描电视 · 上位机（Qt5 + pyserial）

三种内容：
    视频（带音频）  cv2 解码 → 25×16；ffmpeg 流式解码音频 → 16 kHz/8bit → 263 B/包
    图片（无音频）  PNG/JPG/BMP/WEBP/TIF，静态循环
    文字（无音频）  水平滚动 / 垂直滚动 / 静止，三档字号

帧率用滑条拖动，换算成 m<rpm> 下发给板子（rpm = 60 × fps）。

协议（与固件 proto.c / audio.c 逐字节一致）：
    图帧   AA 55 | LEN=600(2,LE) | SEQ | FMT=0x01 | 600B 位平面 | CRC16(2,LE)
    音频包 AA 56 | LEN=256(2,LE) | SEQ | 256B 样本       | CRC16(2,LE)
    CRC16 = CCITT-FALSE（poly 0x1021 / init 0xFFFF / 不反转 / 末异或 0）
    覆盖范围 = 从第 3 个字节起，不含 AA 55 / AA 56

线程模型：
    GUI 线程  只管画界面 + 每 5 ms 调一次 Engine.tick() 生成包
    I/O 线程  从 TxQueue 取包写串口、把收到的字节按行切好发回 GUI
    队列策略  图帧积压时丢【最旧的图帧】（音频和命令不丢）

运行：
    python host_min.py
"""

import collections
import os
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import traceback

import numpy as np
import serial
import serial.tools.list_ports

from PyQt5 import QtCore, QtGui, QtWidgets
from PIL import Image, ImageDraw, ImageFont

# =============================================================================
# 一、常量与协议层（不依赖界面，可以单独 import 做单测）
# =============================================================================

W, H = 25, 16                 # 显示分辨率：列数 × 16 行（列数会被板子状态行的 w= 覆盖）
DATA_BYTES = 600              # = 3 × (W*H/2)，4bit 位平面打包后的帧数据长度
AUDIO_HZ = 16000              # 固件要求的采样率
AUDIO_N = 256                 # 一包样本数
BAUD = 921600                 # UART 用；走 USB CDC 时此值无意义
PREVIEW_W, PREVIEW_H = 640, 256   # 预览框固定尺寸，按比例缩放（25 列和 50 列都能放）


def set_geometry(w, h=16):
    """板子报了几列就按几列打包。返回 True 表示几何变了。

    固件里 PROTO_W 决定帧长：25 列 = 600 B/帧，50 列 = 1200 B/帧。
    对不上就整帧被 CRC/长度挡掉，所以必须跟着板子走。
    """
    global W, H, DATA_BYTES
    w, h = int(w), int(h)
    if w == W and h == H:
        return False
    W, H = w, h
    DATA_BYTES = 3 * (W * H // 2)
    return True

FPS_MIN, FPS_MAX = 12.5, 50.0  # 固件 ARR 夹在 750~3000 rpm，超出几何就不成立了


def _crc_table():
    tbl = []
    for i in range(256):
        c = i << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021) & 0xFFFF if (c & 0x8000) else (c << 1) & 0xFFFF
        tbl.append(c)
    return tbl


_CRC_T = _crc_table()


def crc16(data):
    """CRC16/CCITT-FALSE。自检：crc16(b'123456789') == 0x29B1"""
    crc = 0xFFFF
    for b in data:
        crc = ((crc << 8) & 0xFFFF) ^ _CRC_T[((crc >> 8) ^ b) & 0xFF]
    return crc


def rgb_to_planes(rgb, gamma=1.0):
    """(16,25,3) uint8 RGB → 600 B 位平面。

    gamma < 1 提亮暗部（灯是线性的，而视频是 sRGB，暗部会偏黑）。
    像素 i = row*25+col，放在第 i//2 字节：i 偶数 → 高 4 位，i 奇数 → 低 4 位。
    三平面依次 R(200B) / G(200B) / B(200B)。
    """
    v = rgb.astype(np.float32)
    if gamma != 1.0:
        v = np.power(v / 255.0, float(gamma)) * 15.0 + 0.5
    else:
        v = v * 15.0 / 255.0 + 0.5
    v = np.clip(v, 0, 15).astype(np.uint8)
    flat = v.reshape(-1, 3)                              # (400, 3)
    packed = (flat[0::2] << 4) | flat[1::2]              # (200, 3)
    return packed.T.copy().tobytes()                     # R 平面 + G 平面 + B 平面


def build_image_frame(planes, seq):
    """608 B 图帧。planes 必须是 600 B。"""
    assert len(planes) == DATA_BYTES, (len(planes), DATA_BYTES)
    body = len(planes).to_bytes(2, "little") + bytes((seq & 0xFF, 0x01)) + planes
    return b"\xAA\x55" + body + crc16(body).to_bytes(2, "little")


def build_audio_packet(samples, seq):
    """263 B 音频包。samples 必须是 256 B（0x80 = 静音中点）。"""
    assert len(samples) == AUDIO_N, len(samples)
    body = len(samples).to_bytes(2, "little") + bytes((seq & 0xFF,)) + samples
    return b"\xAA\x56" + body + crc16(body).to_bytes(2, "little")


# =============================================================================
# 二、发送队列：图帧丢旧保新，音频/命令不丢
# =============================================================================

class TxQueue(object):
    def __init__(self, limit=48):
        self._q = collections.deque()
        self._lock = threading.Lock()
        self.limit = limit
        self.n_drop = 0            # 因为积压被丢掉的图帧数

    def put(self, kind, data):
        with self._lock:
            if len(self._q) >= self.limit:
                # 积压了：先丢最旧的一个图帧（图帧是唯一"过期就没意义"的东西）
                dropped = False
                for i, (k, _) in enumerate(self._q):
                    if k == "img":
                        del self._q[i]
                        self.n_drop += 1
                        dropped = True
                        break
                # 一个图帧都没有（纯音频/命令）还积压到这个程度，说明串口已经
                # 完全跟不上：连最旧的也丢，否则队列会无界增长
                if not dropped and len(self._q) >= self.limit * 2:
                    self._q.popleft()
                    self.n_drop += 1
            self._q.append((kind, data))

    def get(self):
        with self._lock:
            return self._q.popleft() if self._q else None

    def clear(self):
        with self._lock:
            self._q.clear()

    def __len__(self):
        with self._lock:
            return len(self._q)


# =============================================================================
# 三、音频：改由电脑本地播放
# =============================================================================
#
# 【2026-12-04 变更】音频不再打包成 AA 56 走串口送给板子。
# 原因：一首 16 kHz/8bit 的音频要占 16 kB/s，50 列时图帧已经吃掉 24 kB/s，
# 加起来逼近 921600 的线速；而且板子那头还要维护 4 KB 环形缓冲 + DMA 双缓冲。
# 现在声音直接在这台电脑上播，串口只跑图像和命令。

def extract_wav(path):
    """把视频的音轨抽成 44.1 kHz 立体声 wav，供电脑本地播放。

    没有音轨 / 没有 ffmpeg 时返回 None（视频照常放，只是没声）。
    用 ffmpeg 而不是 moviepy：moviepy 2.1.2 读到最后一块必抛 OSError。
    """
    try:
        import imageio_ffmpeg
        exe = imageio_ffmpeg.get_ffmpeg_exe()
    except Exception:
        return None
    out = os.path.join(tempfile.gettempdir(),
                       "msTV_audio_%d_%d.wav" % (os.getpid(), int(time.time() * 1000) % 1000000))
    try:
        p = subprocess.run([exe, "-v", "error", "-y", "-i", path, "-vn",
                            "-ac", "2", "-ar", "44100", "-f", "wav", out],
                           capture_output=True)
        if p.returncode != 0 or not os.path.exists(out) or os.path.getsize(out) < 1024:
            return None
        return out
    except Exception:
        return None


class AudioStream(object):
    """【已不用于推流】原来的"16 kHz/8bit 送给板子"的解码器，现仅保留给单测参考。
    板子不再出声，声音由 extract_wav() + 电脑声卡负责。
    """

    def __init__(self, path):
        self.path = path
        self.proc = None
        self.base = 0            # 缓冲第一个样本的绝对索引
        self.buf = bytearray()
        self.eof = False
        self.ok = False
        self.note = ""
        try:
            import imageio_ffmpeg
            self.exe = imageio_ffmpeg.get_ffmpeg_exe()
        except Exception as e:
            self.exe = None
            self.note = "没有 ffmpeg（%s）" % type(e).__name__

    # ---- 内部 ----
    def _spawn(self, t_sec):
        self.close()
        if self.exe is None:
            return
        cmd = [self.exe, "-v", "error", "-nostdin",
               "-ss", "%.3f" % max(0.0, t_sec), "-i", self.path, "-vn",
               "-f", "s16le", "-acodec", "pcm_s16le", "-ac", "1",
               "-ar", str(AUDIO_HZ), "-"]
        try:
            self.proc = subprocess.Popen(cmd, stdout=subprocess.PIPE,
                                         stderr=subprocess.DEVNULL)
        except Exception as e:
            self.proc = None
            self.note = "起 ffmpeg 失败（%s）" % type(e).__name__
            return
        self.base = int(max(0.0, t_sec) * AUDIO_HZ)
        self.buf = bytearray()
        self.eof = False
        self.ok = True

    def _fill(self, upto):
        """读到"缓冲覆盖到 upto 样本"为止（或读到文件尾）。"""
        while not self.eof and self.base + len(self.buf) < upto:
            chunk = self.proc.stdout.read(65536)
            if not chunk:
                self.eof = True
                break
            self.buf.extend(chunk)

    # ---- 对外 ----
    def start(self, t_sec=0.0):
        self._spawn(t_sec)

    def seek(self, t_sec):
        self._spawn(t_sec)

    def read(self, start_sample, n):
        """取第 start 个样本起的 n 个（不足补 0x80 静音）。"""
        if self.exe is None:
            return b"\x80" * n
        if self.proc is None:
            self._spawn(0.0)
            if self.proc is None:
                return b"\x80" * n
        if start_sample < self.base - AUDIO_HZ:      # 往回跳太多：重开
            self._spawn(start_sample / float(AUDIO_HZ))
        self._fill(start_sample + n)
        off = start_sample - self.base
        if off < 0:
            off = 0
        seg = bytes(self.buf[off:off + n])
        if len(seg) < n:
            seg += b"\x80" * (n - len(seg))
        # 回收已经用不到的头部，缓冲始终只有几十 KB
        if off > 65536:
            del self.buf[:off]
            self.base += off
        return seg

    def close(self):
        if self.proc is not None:
            try:
                self.proc.kill()
            except Exception:
                pass
            try:
                self.proc.wait(timeout=0.3)
            except Exception:
                pass
            self.proc = None


# =============================================================================
# 四、内容源
# =============================================================================

def imread_any(path):
    """读图片。用 imdecode 而不是 imread：Windows 上中文路径 + 非 PNG 格式
    时 cv2.imread 会静默返回 None（这就是"只有 png 能用"的根因）。

    读文件字节用 Python 的 open()，不用 np.fromfile —— 后者在 Windows 上会把
    路径按 ANSI 编解码，中文目录同样打不开。"""
    import cv2
    try:
        with open(path, "rb") as f:
            data = np.frombuffer(f.read(), dtype=np.uint8)
        if data.size == 0:
            return None
        return cv2.imdecode(data, cv2.IMREAD_COLOR)
    except Exception:
        return None


# 系统字体候选：Pillow 内置的 load_default() 是纯西文点阵字体，画中文只会出空方框，
# 所以这里按"中文字形完整度"排优先级去找系统 TTF。
_FONT_CANDIDATES = (
    r"C:\Windows\Fonts\msyh.ttc",          # 微软雅黑
    r"C:\Windows\Fonts\msyhbd.ttc",
    r"C:\Windows\Fonts\simhei.ttf",        # 黑体
    r"C:\Windows\Fonts\simsun.ttc",        # 宋体
    r"C:\Windows\Fonts\Deng.ttf",          # 等线
    r"C:\Windows\Fonts\STSONG.TTF",        # 华文宋体
    r"C:\Windows\Fonts\arialuni.ttf",      # Arial Unicode（含 CJK）
    "/System/Library/Fonts/PingFang.ttc",  # macOS
    "/usr/share/fonts/truetype/wqy/wqy-microhei.ttc",   # Linux
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
)


def load_font(px):
    """挑一个能显示中文的字体。返回 (font, 字体名)。"""
    for p in _FONT_CANDIDATES:
        try:
            if os.path.exists(p):
                return ImageFont.truetype(p, px), os.path.basename(p)
        except Exception:
            continue
    try:
        return ImageFont.load_default(size=px), "内置(无中文)"
    except TypeError:                       # Pillow < 10.1
        return ImageFont.load_default(), "内置(无中文)"


class Content(object):
    has_audio = False
    duration = None          # None = 无限
    label = ""
    px_per_s = 20.0

    def frame(self, t):
        raise NotImplementedError

    def audio_read(self, start, n):
        return b"\x80" * n

    def seek(self, t):
        pass

    def close(self):
        pass


class VideoContent(Content):
    """视频 + 流式音频。"""

    def __init__(self, path):
        import cv2

        self.cv2 = cv2
        self.path = path
        self._tmp = None
        self.cap = cv2.VideoCapture(path)
        if not self.cap.isOpened() and not path.isascii():
            # 中文路径兜底：拷到 ASCII 临时名再试一次
            try:
                self._tmp = os.path.join(tempfile.gettempdir(),
                                         "msTV_%d.mp4" % os.getpid())
                shutil.copyfile(path, self._tmp)
                self.cap = cv2.VideoCapture(self._tmp)
            except Exception:
                pass
        if not self.cap.isOpened():
            raise IOError("打不开视频文件")

        fps = self.cap.get(cv2.CAP_PROP_FPS)
        self.video_fps = fps if fps and fps > 0 else 30.0
        n = self.cap.get(cv2.CAP_PROP_FRAME_COUNT) or 0
        self.n_frames = int(n)
        self.duration = (n / self.video_fps) if n > 0 else None

        self.frame_idx = 0
        self.last = np.zeros((H, W, 3), np.uint8)

        # 音频不再经串口送给板子，改成在这台电脑上播：
        # 打开时用 ffmpeg 抽一条 wav 出来，播放/暂停/跳转都由 Host 驱动 Playback。
        self.audio_path = extract_wav(path)
        self.has_audio = self.audio_path is not None
        self.label = "视频 %s（%d 帧, %.1f fps, %s）" % (
            os.path.basename(path), self.n_frames, self.video_fps,
            "带音频·电脑播放" if self.has_audio else "无音频")

    def frame(self, t):
        idx = int(t * self.video_fps)
        if idx < self.frame_idx - 1:                 # 往回跳（seek / 循环）
            self.seek(t)
            idx = int(t * self.video_fps)
        while self.frame_idx <= idx:
            ok, f = self.cap.read()
            if not ok:
                break
            self.last = self.cv2.cvtColor(
                self.cv2.resize(f, (W, H), interpolation=self.cv2.INTER_AREA),
                self.cv2.COLOR_BGR2RGB)
            self.frame_idx += 1
        return self.last

    def seek(self, t):
        idx = max(0, int(t * self.video_fps))
        if self.n_frames:
            idx = min(idx, self.n_frames - 1)
        try:
            self.cap.set(self.cv2.CAP_PROP_POS_FRAMES, idx)
        except Exception:
            pass
        self.frame_idx = idx

    def close(self):
        if self.cap is not None:
            try:
                self.cap.release()
            except Exception:
                pass
            self.cap = None
        if self._tmp:
            try:
                os.remove(self._tmp)
            except Exception:
                pass
            self._tmp = None
        # 抽出来的临时 wav 用完就删（Host 里正在播的那份由 Host 关掉后再删）
        if self.audio_path:
            try:
                os.remove(self.audio_path)
            except Exception:
                pass
            self.audio_path = None


class ImageContent(Content):
    """静态图片，无限循环。支持 PNG/JPG/BMP/WEBP/TIF。"""

    def __init__(self, path):
        import cv2

        img = imread_any(path)
        if img is None:
            raise IOError("读不了图片（格式不支持或路径异常）")
        self.rgb = cv2.cvtColor(cv2.resize(img, (W, H), interpolation=cv2.INTER_AREA),
                                cv2.COLOR_BGR2RGB)
        self.label = "图片 %s（%dx%d）" % (os.path.basename(path), img.shape[1], img.shape[0])

    def frame(self, t):
        return self.rgb


class TextContent(Content):
    """把文字渲染成像素。

    mode = 'h' 水平滚动（走完接回开头，永远循环）
           'v' 垂直滚动（字从下往上走，永远循环）
           'none' 静止（等比缩到 25×16 内居中）
    """

    def __init__(self, text, mode="h", size="中"):
        self.text = text or " "
        self.mode = mode
        self.px_per_s = 20.0

        # 字号：CJK 字形在 16 像素高的窗口里，低于 11px 基本糊成一团
        px = {"小": 11, "中": 13, "大": 16}.get(size, 13)
        font, fname = load_font(px)

        probe = ImageDraw.Draw(Image.new("L", (1, 1)))
        bbox = probe.textbbox((0, 0), self.text, font=font)
        tw = max(1, bbox[2] - bbox[0])
        th = max(1, bbox[3] - bbox[1])
        glyph = Image.new("L", (tw, th), 0)
        ImageDraw.Draw(glyph).text((-bbox[0], -bbox[1]), self.text, fill=255, font=font)
        arr = np.array(glyph, np.uint8)

        # 一行渲染完还是全黑 ⇒ 字体里没有这些字形（典型：内置字体遇到中文）
        self.note = ""
        if int(arr.max()) == 0:
            self.note = "（字体 %s 没有这些字形）" % fname

        if mode == "h":
            # 画布宽 = 文字宽 + 一个窗口宽：滚到末尾就是一段干净空白再接回开头
            self.canvas = np.zeros((H, tw + W), np.uint8)
            y0 = max(0, (H - th) // 2)
            hh = min(H, th)
            self.canvas[y0:y0 + hh, 0:tw] = arr[:hh]
        elif mode == "v":
            # 竖直方向滚动：宽度固定 25，太宽的字先等比缩到 25
            if tw > W:
                nh = max(1, int(round(th * W / float(tw))))
                arr = np.array(Image.fromarray(arr).resize((W, nh), Image.LANCZOS), np.uint8)
                tw, th = W, nh
            self.canvas = np.zeros((th + H, W), np.uint8)
            x0 = max(0, (W - tw) // 2)
            self.canvas[0:th, x0:x0 + tw] = arr
        else:
            canvas = np.zeros((H, W), np.uint8)
            scale = min(W / float(tw), H / float(th), 1.0)
            nw, nh = max(1, int(tw * scale)), max(1, int(th * scale))
            small = np.array(Image.fromarray(arr).resize((nw, nh), Image.LANCZOS), np.uint8)
            x0, y0 = (W - nw) // 2, (H - nh) // 2
            canvas[y0:y0 + nh, x0:x0 + nw] = small
            self.canvas = canvas
            if scale < 0.7:
                self.note += "（字太多，缩得厉害，建议用滚动）"

        self.label = "文字「%s」（%s/%s号/%s）%s" % (
            self.text[:14], {"h": "水平滚动", "v": "垂直滚动"}.get(mode, "静止"),
            size, fname, self.note)

    def frame(self, t):
        if self.mode == "none":
            g = self.canvas
        elif self.mode == "h":
            tiled = np.concatenate([self.canvas, self.canvas], axis=1)
            off = int(t * self.px_per_s) % self.canvas.shape[1]
            g = tiled[:, off:off + W]
        else:                                   # 'v'
            tiled = np.concatenate([self.canvas, self.canvas], axis=0)
            off = int(t * self.px_per_s) % self.canvas.shape[0]
            g = tiled[off:off + H, :]
        return np.dstack([g, g, g])


# =============================================================================
# 五、引擎：内容时钟 + 打包节奏（不依赖 Qt，可以脱离界面单测）
# =============================================================================

class Engine(object):

    def __init__(self, txq):
        self.q = txq
        self.content = None
        self.state = "stopped"       # stopped / playing / paused / finished
        self.fps_cmd = 20.0          # 滑条设定
        self.fps_meas = None         # 状态行实测（帧/秒）
        self.follow_meas = True      # 推帧节奏是否跟随实测转速
        self.gamma = 1.0
        self.loop = True
        self.t0 = 0.0
        self.t_hold = 0.0
        self.next_send = 0.0
        self.seq_img = 0
        self.n_img = 0
        # 声音不走串口了：播放/暂停/跳转时用这个回调通知 Host 去驱动本机声卡
        self.on_transport = None

    # ---- 参数 ----
    def set_fps(self, fps):
        self.fps_cmd = min(max(float(fps), FPS_MIN), FPS_MAX)
        self.next_send = 0.0
        if self.content is not None:
            self.content.px_per_s = self.pacing_fps()

    def pacing_fps(self):
        """实际推帧节奏。跟随实测时夹在设定值的 0.5~1.35 倍内：
        鼓还在爬坡时不至于把帧全丢掉，鼓超速时不至于一帧显示两圈。"""
        f = self.fps_cmd
        if self.follow_meas and self.fps_meas:
            lo, hi = f * 0.5, f * 1.35
            f = min(max(self.fps_meas, lo), hi)
        return f

    def set_content(self, c):
        self.stop()
        if self.content is not None:
            self.content.close()
        self.content = c
        if c is not None:
            c.px_per_s = self.pacing_fps()
        self.seq_img = 0
        self.n_img = 0

    # ---- 时间 ----
    def content_time(self, now):
        if self.state == "playing":
            return now - self.t0
        return self.t_hold

    def duration(self):
        return self.content.duration if self.content is not None else None

    # ---- 播放控制 ----
    def _notify(self, action, t=0.0):
        """通知 Host：内容开始/暂停/跳转了 —— 声音由它在本机播。"""
        if self.on_transport is not None:
            try:
                self.on_transport(action, t)
            except Exception:
                pass

    def start(self, now):
        if self.content is None:
            return False
        self.q.put("cmd", b"c\n")
        self.q.put("cmd", b"m%d\n" % int(round(60.0 * self.fps_cmd)))
        self.t0 = now - self.t_hold
        self.next_send = 0.0
        self.state = "playing"
        self._notify("play", self.t_hold)
        return True

    def pause(self, now):
        if self.state != "playing":
            return
        self.t_hold = now - self.t0
        self.state = "paused"
        self._notify("pause", self.t_hold)

    def resume(self, now):
        if self.state != "paused":
            return
        self.t0 = now - self.t_hold
        self.state = "playing"
        self._notify("resume", self.t_hold)

    def stop(self):
        if self.state != "stopped":
            self._notify("stop", self.t_hold)
        self.state = "stopped"
        self.t_hold = 0.0

    def rewind(self, t=0.0):
        self.t_hold = max(0.0, t)
        self.next_send = 0.0
        if self.content is not None:
            self.content.seek(self.t_hold)

    def seek(self, t, now):
        """拖动进度条：内容时间与声音位置一起跳。"""
        dur = self.duration()
        if dur:
            t = min(max(0.0, t), max(0.0, dur - 0.02))
        self.t_hold = t
        self.t0 = now - t
        self.next_send = 0.0
        if self.content is not None:
            self.content.seek(t)
        self._notify("seek", t)

    # ---- 主节拍 ----
    def tick(self, now):
        if self.content is None or self.state == "stopped":
            return
        t = self.content_time(now)
        dur = self.duration()

        if dur and t >= dur:
            if self.loop:
                self.t0 = now
                self.t_hold = 0.0
                self.next_send = 0.0
                self.content.seek(0.0)
                self._notify("loop", 0.0)
                t = 0.0
            else:
                self.state = "finished"
                self.t_hold = dur
                self._notify("stop", dur)
                t = dur

        # ---- 图像：节奏用墙钟，内容时间用 t ----
        # 暂停时 t 冻结；节奏若跟着 t 走就一帧都不推了，而板子 2 s 收不到帧会回落
        # 到本地图案，所以暂停期间必须继续按 fps 推"同一帧"。
        if now >= self.next_send:
            rgb = self.content.frame(t)
            self.q.put("img", build_image_frame(rgb_to_planes(rgb, self.gamma),
                                                self.seq_img))
            self.seq_img = (self.seq_img + 1) & 0xFF
            self.n_img += 1
            self.next_send = now + 1.0 / max(self.pacing_fps(), 1.0)
            if self.next_send <= now:
                self.next_send = now + 1.0 / max(self.pacing_fps(), 1.0)
            return rgb
        return None


# =============================================================================
# 六、串口 I/O 线程
# =============================================================================

class LinkThread(QtCore.QThread):
    got_line = QtCore.pyqtSignal(str)
    failed = QtCore.pyqtSignal(str)

    def __init__(self, ser, txq, parent=None):
        super(LinkThread, self).__init__(parent)
        self.ser = ser
        self.q = txq
        self.running = True
        self.n_sent = 0

    def run(self):
        rx = bytearray()
        while self.running:
            # 1) 发：一次最多取 16 个包，避免饿死接收
            for _ in range(16):
                item = self.q.get()
                if item is None:
                    break
                try:
                    self.ser.write(item[1])
                    self.n_sent += 1
                except Exception as e:
                    self.failed.emit("写串口失败：%s" % e)
                    self.running = False
                    return
            # 2) 收：不阻塞，攒够一行就发出去
            try:
                n = self.ser.in_waiting
                if n:
                    rx.extend(self.ser.read(n))
                else:
                    time.sleep(0.001)
            except Exception as e:
                self.failed.emit("读串口失败：%s" % e)
                self.running = False
                return
            while True:
                k = rx.find(b"\n")
                if k < 0:
                    break
                line = bytes(rx[:k]).decode("utf-8", "replace").strip("\r")
                del rx[:k + 1]
                if line:
                    self.got_line.emit(line)
            if len(rx) > 8192:          # 板子不该发这么长的行，防跑飞
                del rx[:]

    def stop(self):
        self.running = False


# =============================================================================
# 七、主窗口
# =============================================================================

class CmdEdit(QtWidgets.QLineEdit):
    """命令输入框：↑↓ 翻历史，其余行为照旧。"""
    nav = QtCore.pyqtSignal(int)

    def keyPressEvent(self, ev):
        if ev.key() == QtCore.Qt.Key_Up:
            self.nav.emit(-1)
            return
        if ev.key() == QtCore.Qt.Key_Down:
            self.nav.emit(1)
            return
        super(CmdEdit, self).keyPressEvent(ev)


class Host(QtWidgets.QMainWindow):

    def __init__(self):
        super().__init__()
        self.setWindowTitle("机械扫描电视 · 上位机")
        self.resize(1040, 960)

        self.ser = None
        self.link = None
        self.txq = TxQueue()
        self.engine = Engine(self.txq)
        self.engine.on_transport = self.on_transport
        self.pb = None               # 本机音频播放器（just_playback.Playback）
        self._pb_t = 0.0             # 上次校音的时刻
        self.status = {}
        self.fps_meas_raw = None
        self.drag_progress = False
        self.last_ui = 0.0
        self.last_prog = 0.0
        self.cmd_hist = []           # 手动命令历史，[0] 是最新的一条
        self.hist_pos = -1           # -1 = 正在输入新命令
        self._want_motor = False     # 用户是否要电机转（按过开始=True，按过硬停S=False）
        self.t_mot_guard = 0.0       # 鼓没转时的自动重发节流
        self.t_src_guard = 0.0       # src=FORCE 时的提示节流
        self.n_fallback = 0          # 板子回落到本地图案的次数
        self._prev_s1 = {}           # 上一条状态行（算增量）
        self._diag = None            # 诊断日志文件句柄

        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(5)          # 5 ms 一拍：生成包 + 刷界面

        self._build_ui()
        self.refresh_ports()

    # ------------------------------------------------------------------ 界面
    def _build_ui(self):
        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        root = QtWidgets.QVBoxLayout(central)

        # --- 串口 ---
        gb = QtWidgets.QGroupBox("串口")
        row = QtWidgets.QHBoxLayout(gb)
        self.cmb_port = QtWidgets.QComboBox()
        self.cmb_port.setMinimumWidth(320)
        self.btn_refresh = QtWidgets.QPushButton("刷新")
        self.btn_refresh.clicked.connect(self.refresh_ports)
        self.btn_link = QtWidgets.QPushButton("连接")
        self.btn_link.clicked.connect(self.toggle_link)
        row.addWidget(self.cmb_port, 1)
        row.addWidget(self.btn_refresh)
        row.addWidget(self.btn_link)
        root.addWidget(gb)

        # --- 内容 ---
        gb = QtWidgets.QGroupBox("内容")
        lay = QtWidgets.QVBoxLayout(gb)
        r1 = QtWidgets.QHBoxLayout()
        self.rb_video = QtWidgets.QRadioButton("视频（含音频）")
        self.rb_image = QtWidgets.QRadioButton("图片（无音频）")
        self.rb_text = QtWidgets.QRadioButton("文字（无音频）")
        self.rb_video.setChecked(True)
        for rb in (self.rb_video, self.rb_image, self.rb_text):
            rb.toggled.connect(self.on_source_changed)
            r1.addWidget(rb)
        r1.addStretch()
        self.btn_file = QtWidgets.QPushButton("选择文件…")
        self.btn_file.clicked.connect(self.choose_file)
        r1.addWidget(self.btn_file)
        lay.addLayout(r1)

        r2 = QtWidgets.QHBoxLayout()
        self.ed_text = QtWidgets.QLineEdit()
        self.ed_text.setPlaceholderText("输入要显示的文字")
        self.ed_text.textChanged.connect(self.rebuild)
        self.cmb_mode = QtWidgets.QComboBox()
        self.cmb_mode.addItems(["水平滚动", "垂直滚动", "静止"])
        self.cmb_mode.currentIndexChanged.connect(self.rebuild)
        self.cmb_size = QtWidgets.QComboBox()
        self.cmb_size.addItems(["小", "中", "大"])
        self.cmb_size.setCurrentText("中")
        self.cmb_size.currentIndexChanged.connect(self.rebuild)
        r2.addWidget(self.ed_text, 1)
        r2.addWidget(self.cmb_mode)
        r2.addWidget(self.cmb_size)
        lay.addLayout(r2)

        self.lbl_src = QtWidgets.QLabel("内容：未选择")
        self.lbl_src.setStyleSheet("color:#555")
        lay.addWidget(self.lbl_src)
        root.addWidget(gb)

        # --- 帧率 + 亮度 ---
        gb = QtWidgets.QGroupBox("帧率 / 亮度")
        lay = QtWidgets.QGridLayout(gb)
        self.sld = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.sld.setRange(int(FPS_MIN * 10), int(FPS_MAX * 10))
        self.sld.setValue(200)
        self.sld.setTickInterval(25)
        self.sld.setTickPosition(QtWidgets.QSlider.TicksBelow)
        self.sld.valueChanged.connect(self.on_fps)
        self.lbl_fps = QtWidgets.QLabel("20.0 fps  →  m1200")
        self.lbl_fps.setMinimumWidth(180)
        self.chk_follow = QtWidgets.QCheckBox("推帧跟随实测转速")
        self.chk_follow.setChecked(True)
        self.chk_follow.toggled.connect(self.on_follow)
        lay.addWidget(QtWidgets.QLabel("帧率"), 0, 0)
        lay.addWidget(self.sld, 0, 1)
        lay.addWidget(self.lbl_fps, 0, 2)
        lay.addWidget(self.chk_follow, 0, 3)

        self.sld_gamma = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.sld_gamma.setRange(40, 120)          # gamma = 0.40 ~ 1.20
        self.sld_gamma.setValue(100)
        self.sld_gamma.valueChanged.connect(self.on_gamma)
        self.lbl_gamma = QtWidgets.QLabel("γ=1.00（<1 提亮暗部）")
        self.lbl_gamma.setMinimumWidth(180)
        lay.addWidget(QtWidgets.QLabel("画面"), 1, 0)
        lay.addWidget(self.sld_gamma, 1, 1)
        lay.addWidget(self.lbl_gamma, 1, 2)
        root.addWidget(gb)

        # --- 进度 + 控制 ---
        gb = QtWidgets.QGroupBox("播放")
        lay = QtWidgets.QVBoxLayout(gb)
        r3 = QtWidgets.QHBoxLayout()
        self.sld_pos = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.sld_pos.setRange(0, 1000)
        self.sld_pos.setEnabled(False)
        self.sld_pos.sliderPressed.connect(self.on_pos_press)
        self.sld_pos.sliderReleased.connect(self.on_pos_release)
        self.lbl_pos = QtWidgets.QLabel("--:-- / --:--")
        self.lbl_pos.setMinimumWidth(130)
        r3.addWidget(self.sld_pos, 1)
        r3.addWidget(self.lbl_pos)
        lay.addLayout(r3)

        r4 = QtWidgets.QHBoxLayout()
        self.btn_play = QtWidgets.QPushButton("▶ 开始")
        self.btn_play.setMinimumHeight(38)
        self.btn_play.clicked.connect(self.toggle_play)
        self.btn_stop = QtWidgets.QPushButton("■ 停止推送")
        self.btn_stop.clicked.connect(self.stop_all)
        self.btn_mstop = QtWidgets.QPushButton("⚠ 电机硬停 S")
        self.btn_mstop.clicked.connect(self.on_motor_stop)
        self.chk_loop = QtWidgets.QCheckBox("循环播放")
        self.chk_loop.setChecked(True)
        self.chk_loop.toggled.connect(self.on_loop)
        r4.addWidget(self.btn_play, 2)
        r4.addWidget(self.btn_stop)
        r4.addWidget(self.btn_mstop)
        r4.addWidget(self.chk_loop)
        lay.addLayout(r4)
        root.addWidget(gb)

        # --- 手动命令 ---
        gb = QtWidgets.QGroupBox("串口命令（回车发送，↑↓ 翻历史）")
        lay = QtWidgets.QVBoxLayout(gb)
        r5 = QtWidgets.QHBoxLayout()
        self.ed_cmd = CmdEdit()
        self.ed_cmd.setPlaceholderText(
            "例如  ?   e   c   p1   L15,0,8   W1000,400,267   b300   m1200   S")
        self.ed_cmd.returnPressed.connect(self.on_cmd_send)
        self.ed_cmd.nav.connect(self.hist_nav)
        self.btn_send = QtWidgets.QPushButton("发送")
        self.btn_send.clicked.connect(self.on_cmd_send)
        r5.addWidget(self.ed_cmd, 1)
        r5.addWidget(self.btn_send)
        lay.addLayout(r5)

        r6 = QtWidgets.QHBoxLayout()
        r6.addWidget(QtWidgets.QLabel("常用"))
        for label, cmd, tip in (
                ("?", "?", "帮助 + 统计"),
                ("stats", "e", "两行统计"),
                ("regs", "w", "寄存器快照"),
                ("自检", "x", "协议自检"),
                ("交回PC", "c", "交回上位机画面"),
                ("色条", "p0", "本地八色条"),
                ("全白", "p1", "全白图案"),
                ("释放L", "L", "释放 RGB 锁定"),
                ("硬停S", "S", "电机立刻断油门"),
                ("音频开", "A1", "受控播放"),
                ("音频关", "A0", "停 DAC/TIM6"),
                ("遮挡300", "b300", "屏蔽索引 300 ms（失锁注入）")):
            b = QtWidgets.QPushButton(label)
            b.setMaximumWidth(72)
            b.setToolTip("发送：%s  —  %s" % (cmd, tip))
            b.clicked.connect(lambda _c=False, t=cmd: self.send_cmd_text(t))
            r6.addWidget(b)
        r6.addStretch()
        lay.addLayout(r6)
        root.addWidget(gb)

        # --- 预览 + 状态 ---
        row = QtWidgets.QHBoxLayout()
        self.preview = QtWidgets.QLabel("预览")
        self.preview.setFixedSize(PREVIEW_W, PREVIEW_H)
        self.preview.setAlignment(QtCore.Qt.AlignCenter)
        self.preview.setStyleSheet("background:#111;color:#666;border:1px solid #444")
        row.addWidget(self.preview)
        self.lbl_status = QtWidgets.QLabel("—")
        self.lbl_status.setAlignment(QtCore.Qt.AlignTop | QtCore.Qt.AlignLeft)
        self.lbl_status.setMinimumWidth(420)
        self.lbl_status.setStyleSheet("font-family:Consolas,monospace;color:#333")
        row.addWidget(self.lbl_status, 1)
        root.addLayout(row)

        self.log_box = QtWidgets.QPlainTextEdit()
        self.log_box.setReadOnly(True)
        self.log_box.setMaximumBlockCount(400)
        self.log_box.setFixedHeight(110)
        root.addWidget(self.log_box)

        self._sync_source_widgets()

    def log(self, s):
        self.log_box.appendPlainText("%s  %s" % (time.strftime("%H:%M:%S"), s))

    # ------------------------------------------------------------------ 串口
    def refresh_ports(self):
        self.cmb_port.clear()
        for p in serial.tools.list_ports.comports():
            self.cmb_port.addItem("%s  %s" % (p.device, p.description or ""), p.device)
        if self.cmb_port.count() == 0:
            self.cmb_port.addItem("（没找到串口）", None)

    def toggle_link(self):
        if self.ser is not None:
            self.disconnect_port()
            return
        dev = self.cmb_port.currentData()
        if not dev:
            QtWidgets.QMessageBox.warning(self, "提示", "没有可用串口")
            return
        try:
            self.ser = serial.Serial(dev, BAUD, timeout=0, write_timeout=0.2)
        except Exception as e:
            QtWidgets.QMessageBox.critical(self, "打开失败", str(e))
            return
        self.link = LinkThread(self.ser, self.txq)
        self.link.got_line.connect(self.on_line)
        self.link.failed.connect(self.on_link_failed)
        self.link.start()
        self.btn_link.setText("断开")
        self.log("已连接 " + dev)
        self.open_diag()
        self.txq.put("cmd", b"c\n")

    # ---- 诊断日志：出问题时有据可查（也可以直接看"★ 回落"那几行） ----
    def open_diag(self):
        self.close_diag()
        try:
            path = os.path.join(os.getcwd(), "host_diag.log")
            self._diag = open(path, "a", encoding="utf-8")
            self._diag.write("\n===== %s  %s  %s =====\n" % (
                time.strftime("%Y-%m-%d %H:%M:%S"), self.cmb_port.currentText(),
                "上限 %d" % self.txq.limit))
            self._diag.flush()
            self.log("诊断日志：%s" % path)
        except Exception:
            self._diag = None

    def close_diag(self):
        if getattr(self, "_diag", None) is not None:
            try:
                self._diag.close()
            except Exception:
                pass
            self._diag = None

    def disconnect_port(self):
        self.stop_all()
        if self.link is not None:
            self.link.stop()
            self.link.wait(500)
            self.link = None
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
        self.close_diag()
        self.btn_link.setText("连接")
        self.log("已断开")

    def on_link_failed(self, msg):
        self.log(msg)
        self.disconnect_port()

    def on_line(self, s):
        if s.startswith("[S1]"):
            for tok in s[4:].split():
                if "=" in tok:
                    k, v = tok.split("=", 1)
                    self.status[k] = v
            # 板子报的列数 → 自动适配帧长（25 列 600 B/帧，50 列 1200 B/帧）。
            # 对不上就整帧被长度/CRC 挡掉，所以必须跟着板子走。
            try:
                bw = int(self.status.get("w", "0"))
            except ValueError:
                bw = 0
            if bw > 0 and set_geometry(bw):
                self.on_geometry_changed(bw)
            # 实测转速 → 推帧节奏
            try:
                rpm = int(self.status.get("rpm", "0"))
            except ValueError:
                rpm = 0
            if rpm > 0 and self.status.get("lock") == "1":
                f = rpm / 60.0
                self.fps_meas_raw = f if self.fps_meas_raw is None \
                    else 0.7 * self.fps_meas_raw + 0.3 * f
                self.engine.fps_meas = self.fps_meas_raw
            else:
                self.fps_meas_raw = None
                self.engine.fps_meas = None
            self.track_fallback()
            return
        if self._diag is not None:
            try:
                self._diag.write("! %s %s\n" % (time.strftime("%H:%M:%S"), s))
                self._diag.flush()
            except Exception:
                pass
        self.log(s)

    def on_geometry_changed(self, w):
        """板子换分辨率了（25↔50 列）。已载入的内容是按旧尺寸算的，必须重选。"""
        self._stop_audio()
        self.engine.set_content(None)
        self.lbl_src.setText("内容：未选择（板子改成 %d 列，请重新选）" % w)
        self._sync_progress_enabled()
        self.log("板子报 %d 列 → 每帧 %d B。已清空内容，请重新选择" % (w, DATA_BYTES))

    # ---- 回落检测：src 从 PC 跳到 PAT 就记一次，并带上那一秒的增量 ----
    @staticmethod
    def _num(d, k):
        try:
            return int(d.get(k, "0"))
        except (TypeError, ValueError):
            return 0

    def track_fallback(self):
        prev = self._prev_s1
        cur = self.status
        d = {k: self._num(cur, k) - self._num(prev, k)
             for k in ("rok", "fok", "drop", "bad", "rx", "ok")}
        psrc, src = prev.get("src"), cur.get("src")

        # 只统计"正在推送时被板子踢回本地图案"，那才是异常
        if (psrc and psrc != "PAT" and src == "PAT"
                and self.engine.state in ("playing", "paused")):
            self.n_fallback += 1
            self.log("★ 板子回落到本地图案（第 %d 次）｜上一秒 rok %+d  bad %+d  "
                     "drop %+d  rx %+d  鼓=%s" % (
                         self.n_fallback, d["rok"], d["bad"], d["drop"],
                         d["rx"], cur.get("mot", "-")))

        if self._diag is not None:
            try:
                self._diag.write(
                    "%s src=%-5s mot=%-5s lock=%s rpm=%-5s per=%-6s "
                    "rok=%s fok=%s drop=%s bad=%s rx=%s | d_rok=%d d_fok=%d "
                    "d_bad=%d d_rx=%d d_ok=%d | fps_cmd=%.1f fps_send=%.1f q=%d\n" % (
                        time.strftime("%H:%M:%S"), src or "-", cur.get("mot", "-"),
                        cur.get("lock", "-"), cur.get("rpm", "-"), cur.get("per", "-"),
                        cur.get("rok", "-"), cur.get("fok", "-"), cur.get("drop", "-"),
                        cur.get("bad", "-"), cur.get("rx", "-"),
                        d["rok"], d["fok"], d["bad"], d["rx"], d["ok"],
                        self.engine.fps_cmd, self.engine.pacing_fps(), len(self.txq)))
                self._diag.flush()
            except Exception:
                pass
        self._prev_s1 = dict(cur)

    # ------------------------------------------------------------------ 手动命令
    def send_cmd_text(self, text):
        """把一条文本命令塞进发送队列。

        约束（都来自固件 proto.c 的文本行规则）：
          · 只能是 ASCII 0x20..0x7E；非 ASCII 字节会被当二进制垃圾，整行作废；
          · 最长 63 字节（PROTO_TEXT_MAX = 64，含结尾 NUL）；
          · 必须以 '\n' 结尾，这里统一补。
        """
        s = (text or "").strip()
        if not s:
            return
        if self.ser is None:
            self.log("未连接串口，命令「%s」没发出去" % s)
            return
        try:
            raw = s.encode("ascii")
        except UnicodeEncodeError:
            self.log("命令只能是 ASCII（固件会把非 ASCII 字节当垃圾，整行作废）：「%s」" % s)
            return
        if len(raw) > 63:
            self.log("命令太长（%d > 63 字节），已截断" % len(raw))
            raw = raw[:63]
            s = raw.decode("ascii", "replace")
        self.txq.put("cmd", raw + b"\n")
        self.log("→ " + s)
        if s in ("S", "s"):
            self._want_motor = False      # 手动停了电机，别再自动帮他起转

        # 两条容易踩的坑，顺手提示一下
        if s[0] == "p" and len(s) > 1 and s[1].isdigit():
            self.log("   p<n> 会让板子停在本地图案（s_src_forced=1），发 c 才交回上位机")
        elif s[0] == "W" and len(s) > 1 and " " in s and "," not in s:
            self.log("   W 的三数形式只能用逗号：W1000,400,267（空格会被当一个数）")

        if self.cmd_hist[:1] != [s]:
            self.cmd_hist.insert(0, s)
            del self.cmd_hist[50:]
        self.hist_pos = -1
        self.ed_cmd.selectAll()

    def on_cmd_send(self):
        self.send_cmd_text(self.ed_cmd.text())

    def hist_nav(self, direction):
        """↑（-1）翻更旧的，↓（+1）翻更新的，翻到底回空。"""
        if not self.cmd_hist:
            return
        if direction < 0:
            self.hist_pos = min(self.hist_pos + 1, len(self.cmd_hist) - 1)
        else:
            self.hist_pos = max(self.hist_pos - 1, -1)
        self.ed_cmd.setText("" if self.hist_pos < 0 else self.cmd_hist[self.hist_pos])

    # ------------------------------------------------------------------ 内容
    def on_source_changed(self):
        self.stop_all()
        self._sync_source_widgets()
        self.rebuild(force=True)

    def _sync_source_widgets(self):
        is_text = self.rb_text.isChecked()
        self.ed_text.setEnabled(is_text)
        self.cmb_mode.setEnabled(is_text)
        self.cmb_size.setEnabled(is_text)
        self.btn_file.setEnabled(not is_text)

    def choose_file(self):
        if self.rb_video.isChecked():
            flt = "视频 (*.mp4 *.avi *.mov *.mkv *.wmv)"
        else:
            flt = "图片 (*.png *.jpg *.jpeg *.bmp *.webp *.tif *.tiff)"
        path, _ = QtWidgets.QFileDialog.getOpenFileName(self, "选择文件", "", flt)
        if not path:
            return
        self.stop_all()
        QtWidgets.QApplication.setOverrideCursor(QtCore.Qt.WaitCursor)
        try:
            c = VideoContent(path) if self.rb_video.isChecked() else ImageContent(path)
        except Exception as e:
            QtWidgets.QApplication.restoreOverrideCursor()
            QtWidgets.QMessageBox.critical(self, "打开失败", str(e))
            return
        QtWidgets.QApplication.restoreOverrideCursor()
        self.engine.set_content(c)
        self.attach_audio(c)
        self.lbl_src.setText("内容：" + c.label)
        self.show_frame(c.frame(0.0))
        self._sync_progress_enabled()
        self.log("已载入：" + c.label)

    def rebuild(self, force=False):
        """文字随输入实时重建；视频/图片走 choose_file。"""
        if not self.rb_text.isChecked():
            return
        if not force and self.engine.state != "stopped":
            return                     # 正在播就别每敲一个字就重建
        text = self.ed_text.text().strip()
        if not text:
            self.attach_audio(None)      # 切到没内容的文字模式：先把本机声音停掉
            self.engine.set_content(None)
            self.lbl_src.setText("内容：未输入文字")
            self._sync_progress_enabled()
            return
        mode = {"水平滚动": "h", "垂直滚动": "v"}.get(self.cmb_mode.currentText(), "none")
        c = TextContent(text, mode, self.cmb_size.currentText())
        c.px_per_s = self.engine.pacing_fps()
        self.engine.set_content(c)
        self.attach_audio(None)          # 文字没有音轨，把上一段视频的声音停掉
        self.lbl_src.setText("内容：" + c.label)
        self.show_frame(c.frame(0.0))
        self._sync_progress_enabled()
        self.log("已更新：" + c.label)

    def _sync_progress_enabled(self):
        dur = self.engine.duration()
        self.sld_pos.setEnabled(bool(dur))

    # ------------------------------------------------------------------ 参数
    def on_fps(self, _v=None):
        fps = self.sld.value() / 10.0
        rpm = int(round(60.0 * fps))
        self.engine.set_fps(fps)
        self.lbl_fps.setText("%.1f fps  →  m%d" % (fps, rpm))
        if self.ser is not None:
            self.txq.put("cmd", b"m%d\n" % rpm)

    def on_follow(self, on):
        self.engine.follow_meas = bool(on)
        if not on:
            self.engine.fps_meas = None

    def on_gamma(self, v):
        self.engine.gamma = v / 100.0
        self.lbl_gamma.setText("γ=%.2f（<1 提亮暗部）" % self.engine.gamma)

    def on_loop(self, on):
        self.engine.loop = bool(on)

    # ------------------------------------------------------------------ 进度
    def on_pos_press(self):
        self.drag_progress = True

    def on_pos_release(self):
        self.drag_progress = False
        dur = self.engine.duration()
        if dur:
            self.engine.seek(self.sld_pos.value() / 1000.0 * dur, time.monotonic())
            self.log("跳到 %.2f s" % (self.sld_pos.value() / 1000.0 * dur))

    # ------------------------------------------------------------------ 播放
    def toggle_play(self):
        if self.engine.content is None:
            QtWidgets.QMessageBox.information(self, "提示", "先选段视频 / 张图片 / 输入文字")
            return
        if self.ser is None:
            QtWidgets.QMessageBox.information(self, "提示", "先连接串口")
            return
        now = time.monotonic()
        eng = self.engine
        if eng.state in ("stopped", "finished"):
            if eng.state == "finished":
                eng.rewind(0.0)
            eng.start(now)
            self._want_motor = True      # 开始推送 = 也要电机转（start() 会发 m<rpm>）
            self.t_mot_guard = 0.0
            self.btn_play.setText("⏸ 暂停")
            self.log("开始推送：%s" % eng.content.label)
        elif eng.state == "playing":
            eng.pause(now)
            self.btn_play.setText("▶ 继续")
        else:
            eng.resume(now)
            self.btn_play.setText("⏸ 暂停")

    def stop_all(self):
        self.engine.stop()          # 会经 on_transport 停掉本机声音
        self._want_motor = False
        self.btn_play.setText("▶ 开始")

    def on_motor_stop(self):
        """硬停：用户主动收油，之后别再自动帮他起转。"""
        self._want_motor = False
        self.txq.put("cmd", b"S\n")
        self.log("已发 S 硬停电机（不再自动起转；要重新跑请按开始）")

    # ------------------------------------------------------------------ 主循环
    def tick(self):
        now = time.monotonic()
        rgb = self.engine.tick(now)
        if rgb is not None:
            self.show_frame(rgb)
        self.sync_audio(now)
        if now - self.last_ui > 0.1:
            self.last_ui = now
            self.update_status()
            self.update_progress(now)
            self.board_guard(now)
            if self.engine.state == "finished" and self.btn_play.text().startswith("⏸"):
                self.btn_play.setText("▶ 重放")

    def board_guard(self, now):
        """盯板子的状态，替用户纠正两种"看起来卡住"的情形。

        背景（固件设计）：一帧只有在【索引脉冲】那一刻才会被提交上屏。所以
          · 鼓不转 → 没有索引 → 待提交的那帧永远挂着 → 之后每一帧都被丢弃，
            画面停在本地图案上，推多少帧都没用；
          · 发过 p<n> 或按过 KEY1 → s_src_forced=1 → 帧被有意丢弃。
        这两种都不是"坏了"，但不看状态行根本看不出来。
        """
        if self.ser is None or self.engine.state not in ("playing", "paused"):
            return
        mot = self.status.get("mot", "")
        src = self.status.get("src", "")
        rpm = int(round(60.0 * self.engine.fps_cmd))

        # ① 鼓没转：只要用户不是主动硬停的，就帮他重新下发目标转速
        if (self._want_motor and mot == "IDLE" and rpm > 0
                and now - self.t_mot_guard > 5.0):
            self.t_mot_guard = now
            self.txq.put("cmd", b"m%d\n" % rpm)
            self.log("鼓没转（mot=IDLE）：帧要等索引脉冲才会上屏。已重发 m%d 让它转起来" % rpm)

        # ② 画面被 p<n>/KEY1 按住：只提示，不擅自抢回来（可能是用户故意在看图案）
        if src == "FORCE" and now - self.t_src_guard > 5.0:
            self.t_src_guard = now
            self.log("画面被 p<n>/KEY1 按住（src=FORCE）：板子正在丢帧，发 c 或在命令框敲 c 交回")

    # ------------------------------------------------------------------ 本机音频
    def _stop_audio(self):
        if self.pb is not None:
            try:
                self.pb.stop()
            except Exception:
                pass
            self.pb = None

    def attach_audio(self, c):
        """内容换了：把它的音轨装进本机播放器（不发声，等开始）。"""
        self._stop_audio()
        if c is None or not getattr(c, "has_audio", False):
            return
        path = getattr(c, "audio_path", None)
        if not path:
            return
        try:
            from just_playback import Playback
            pb = Playback()
            pb.load_file(path)
            self.pb = pb
            self.log("音频：本机播放（不走串口）")
        except Exception as e:
            self.pb = None
            self.log("本机音频不可用：%s" % e)

    def on_transport(self, action, t=0.0):
        """Engine 的播放状态变了 → 同步本机声音。

        【just_playback 的坑，实测】seek() 必须在 play() **之后**调用才生效：
        先 seek 再 play 会被忽略，声音从 0 开始。所以下面统一"先 play 再 seek"。
        暂停状态下不 seek（会短暂出声），等 resume 时带上 t 一次定位过去。
        """
        pb = self.pb
        if pb is None:
            return
        try:
            if action in ("play", "resume"):
                pb.play()
                if t > 0.01:
                    pb.seek(t)
            elif action == "pause":
                pb.pause()
            elif action == "stop":
                pb.stop()
            elif action == "seek":
                if pb.playing:
                    pb.seek(max(0.0, t))
            elif action == "loop":
                pb.seek(0.0)
                pb.play()
        except Exception as e:
            self.log("本机音频：%s" % e)

    def sync_audio(self, now):
        """每 0.5 s 把声音位置拉回内容时间，防止 PC 声卡与推帧时钟漂移。"""
        if self.pb is None or self.engine.state != "playing":
            return
        if now - self._pb_t < 0.5:
            return
        self._pb_t = now
        try:
            if abs(self.pb.curr_pos - self.engine.content_time(now)) > 0.25:
                self.pb.seek(self.engine.content_time(now))
        except Exception:
            pass

    def update_progress(self, now):
        dur = self.engine.duration()
        if not dur or self.drag_progress:
            return
        t = max(0.0, min(self.engine.content_time(now), dur))
        self.sld_pos.setValue(int(t / dur * 1000))
        self.lbl_pos.setText("%s / %s" % (_mmss(t), _mmss(dur)))

    def show_frame(self, rgb):
        img = np.ascontiguousarray(rgb, dtype=np.uint8)
        hh, ww = img.shape[0], img.shape[1]
        qimg = QtGui.QImage(img.data, ww, hh, 3 * ww, QtGui.QImage.Format_RGB888)
        # 预览严格 1:1 —— 每个显示像素对应一个物理像素，放大倍数取【整数】：
        # 25 列 → 25 倍 = 400×256；50 列 → 12 倍 = 600×192。
        # 用非整数倍（比如 640/50 = 12.8）会让像素宽窄不一，看起来像"抖动的竖纹"，
        # 那种伪影很容易被误当成显示问题。
        sc = max(1, min(PREVIEW_W // ww, PREVIEW_H // hh))
        pix = QtGui.QPixmap.fromImage(qimg).scaled(
            ww * sc, hh * sc,
            QtCore.Qt.KeepAspectRatio, QtCore.Qt.FastTransformation)
        self.preview.setPixmap(pix)

    def verdict(self):
        """一句话说清"现在到底卡在哪"，省得盯一堆数字。"""
        st = self.status
        eng = self.engine
        if eng.state not in ("playing", "paused"):
            return "未在推送（板子 2 s 收不到帧就回落本地图案）"
        mot = st.get("mot", "")
        src = st.get("src", "")
        if src == "FORCE":
            return "画面被 p<n>/KEY1 按住 —— 板子在丢帧，发 c 交回"
        if mot in ("IDLE", ""):
            return "鼓没转 —— 没有索引脉冲，帧永远上不了屏（发 m<rpm> 起转）"
        if mot == "FAULT":
            return "电机 FAULT —— 没扫到可信用脉冲，查供电/接线"
        if mot in ("ARM", "SEEK", "SLOPE"):
            return "电机起转中（%s）—— 再等几秒" % mot
        if src == "PAT":
            return "板子仍显示本地图案 —— 帧还没被接受（看 rok 涨不涨）"
        return "正常"

    def update_status(self):
        st = self.status
        eng = self.engine
        self.lbl_status.setText(
            "鼓 %s · 画面 %s · %s rpm\n"
            "收到 %s · 上屏 %s · 丢 %s · 坏 %s\n"
            "本机 %.1f fps%s · 回落 %d 次\n"
            "▶ %s" % (
                st.get("mot", "—"), st.get("src", "—"), st.get("rpm", "—"),
                st.get("rok", "—"), st.get("fok", "—"),
                st.get("drop", "—"), st.get("bad", "—"),
                eng.pacing_fps(),
                ("（实测 %.1f）" % eng.fps_meas) if eng.fps_meas else "",
                self.n_fallback,
                self.verdict()))

    # ------------------------------------------------------------------ 退出
    def closeEvent(self, ev):
        self.stop_all()
        self._stop_audio()
        if self.link is not None:
            self.link.stop()
            self.link.wait(800)
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
        self.engine.set_content(None)
        self.close_diag()
        ev.accept()


def _mmss(t):
    t = int(max(0, t))
    return "%d:%02d" % (t // 60, t % 60)


def _install_crash_guard(win):
    """把 Qt 槽函数里的未捕获异常变成"日志一行"，而不是让整个进程静默消失。

    PyQt5 在槽函数里遇到未捕获异常时默认会 qFatal()，进程直接 abort ——
    用户看到的就是"上位机自己崩掉了"，连报错都没有。装了 excepthook 之后
    异常会走这里：打印到控制台 + 写进界面日志，程序继续跑。
    """
    def hook(t, v, tb):
        msg = "".join(traceback.format_exception(t, v, tb))
        sys.stderr.write(msg)
        try:
            win.log("!! 内部异常（已拦下，程序继续）：%s: %s" % (t.__name__, v))
        except Exception:
            pass
    sys.excepthook = hook


def main():
    app = QtWidgets.QApplication(sys.argv)
    app.setStyle("Fusion")
    win = Host()
    _install_crash_guard(win)
    win.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
