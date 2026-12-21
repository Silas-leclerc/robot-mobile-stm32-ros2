#! /usr/bin/python3
#
# IHM PC_HOST — robot mobile ROS2 (STM32 micro-ROS + caméra RPi)
#
# colcon build --packages-select pyqt_rcv_cam_ihm_ros2
# . install/setup.bash
# ros2 run pyqt_rcv_cam_ihm_ros2 rcv_cam_ihm

import csv
import os
import signal
import sys
import time
from collections import deque
from functools import partial
from math import ceil

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String

from PyQt5 import QtCore
from PyQt5.QtCore import Qt, QRectF, QPointF
from PyQt5.QtGui import (QColor, QFont, QFontDatabase, QImage, QKeySequence,
                         QPainter, QPainterPath, QPen, QPixmap, QPolygonF)
from PyQt5.QtWidgets import (QApplication, QFileDialog, QFrame, QGridLayout,
                             QHBoxLayout, QLabel, QMainWindow, QPushButton,
                             QShortcut, QSizePolicy, QSlider, QVBoxLayout,
                             QWidget)

########################################################################
# Réglages — à ajuster selon le robot
########################################################################
MAX_RPM = 700              # borne haute du curseur de vitesse
SPEED_DEFAULT = 200        # position initiale du curseur

IR_WARN = 1000             # IR avant (ADC brut : plus grand = plus proche)
IR_DANGER = 2000           # = seuil de détection utilisé par le firmware
DIST_WARN = 300            # laser arrière, en mm
DIST_DANGER = 200          # = seuil de détection utilisé par le firmware

TRACK_ZONE = (220, 420)    # zone "objet centré" du mode tracking (image 640 px)
IMG_W = 640

STALE_S = 2.0              # sans nouvelle donnée au-delà : on considère la liaison perdue
PLOT_WINDOW_S = 20.0       # durée affichée sur la courbe
PLOT_KEEP_S = 120.0        # durée conservée en mémoire (export CSV)
MIN_FRAME_INTERVAL = 0.04  # 25 images/s max côté affichage

########################################################################
# Palette
########################################################################
SIDEBAR = "#15182b"
SIDEBAR_2 = "#1f2440"
SB_TEXT = "#e2e8f0"
SB_MUTED = "#8b92b8"
CONTENT = "#eef1f6"
CARD = "#ffffff"
BORDER = "#dde3ec"
TEXT = "#1e2235"
MUTED = "#7b839c"
PRIMARY = "#6d5efc"
PRIMARY_L = "#8b7dff"
GREEN = "#16c79a"
AMBER = "#f6a609"
RED = "#f0506e"
C_RIGHT = "#ff8a3d"        # moteur droit (courbe + barre)
GREY = "#b8bfd0"
TRACK_BG = "#e9edf5"

STATE_COLOR = {"ok": GREEN, "warn": AMBER, "bad": RED, "none": GREY}

PALETTE = dict(SIDEBAR=SIDEBAR, SIDEBAR_2=SIDEBAR_2, SB_TEXT=SB_TEXT, SB_MUTED=SB_MUTED,
               CONTENT=CONTENT, CARD=CARD, BORDER=BORDER, TEXT=TEXT, MUTED=MUTED,
               PRIMARY=PRIMARY, PRIMARY_L=PRIMARY_L, GREEN=GREEN, AMBER=AMBER, RED=RED)

QSS = """
QMainWindow, QWidget#root, QWidget#content { background: %(CONTENT)s; }
QLabel { background: transparent; }
QStatusBar { background: %(CONTENT)s; color: %(MUTED)s; }
QStatusBar::item { border: none; }

QFrame#sidebar { background: %(SIDEBAR)s; }
QFrame#sbCard { background: %(SIDEBAR_2)s; border-radius: 12px; }
QFrame#panel { background: %(CARD)s; border: 1px solid %(BORDER)s; border-radius: 12px; }
QLabel#logo { background: %(PRIMARY)s; color: #ffffff; border-radius: 12px;
              font-weight: bold; font-size: 13pt; }
QLabel#video { background: #141826; border-radius: 8px; color: #8b92b8; padding: 10px; }

QPushButton { border: none; font-weight: bold; }

QPushButton[role="mode"] { background: %(SIDEBAR_2)s; color: %(SB_TEXT)s; border-radius: 10px;
                           text-align: left; padding-left: 14px; min-height: 38px; font-size: 11pt; }
QPushButton[role="mode"]:hover { background: #2a3056; }
QPushButton[role="mode"][accent="track"]:checked { background: %(GREEN)s; color: #0e1020; }
QPushButton[role="mode"][accent="alea"]:checked { background: %(AMBER)s; color: #0e1020; }
QPushButton[role="mode"][accent="manuel"]:checked { background: %(PRIMARY_L)s; color: #0e1020; }

QPushButton[role="dpad"] { background: %(SIDEBAR_2)s; color: %(SB_TEXT)s; border-radius: 10px; font-size: 16pt; }
QPushButton[role="dpad"]:hover { background: %(PRIMARY_L)s; color: #0e1020; }
QPushButton[role="dpad"]:pressed { background: %(PRIMARY)s; color: #ffffff; }

QPushButton#stopBtn { background: %(RED)s; color: #ffffff; border-radius: 10px; font-size: 13pt; }
QPushButton#stopBtn:hover { background: #ff6b86; }
QPushButton#stopBtn:pressed { background: #d63a58; }

QPushButton#sendBtn { background: %(SIDEBAR_2)s; color: %(SB_MUTED)s; border-radius: 10px;
                      min-height: 36px; font-size: 10pt; }
QPushButton#sendBtn[dirty="true"] { background: %(PRIMARY)s; color: #ffffff; }
QPushButton#sendBtn[dirty="true"]:hover { background: %(PRIMARY_L)s; color: #0e1020; }

QPushButton[role="tool"] { background: %(CONTENT)s; color: %(TEXT)s; border: 1px solid %(BORDER)s;
                           border-radius: 8px; padding: 4px 12px; }
QPushButton[role="tool"]:hover { background: #e2e6f0; }

QSlider::groove:horizontal { height: 6px; background: %(SIDEBAR_2)s; border-radius: 3px; }
QSlider::sub-page:horizontal { background: %(PRIMARY_L)s; border-radius: 3px; }
QSlider::handle:horizontal { background: #ffffff; border: 3px solid %(PRIMARY_L)s;
                             width: 16px; height: 16px; margin: -6px 0; border-radius: 10px; }
"""

########################################################################
# Ordres compréhensibles par le firmware (/command/move)
########################################################################
#             commande          -> (texte affiché,            libellé courbe, bouton, couleur)
ORDERS = {
    "MODE_STOP":         ("Stop",                       "stop",      None,             RED),
    "MODE_TRACKING":     ("Tracking",                   "tracking",  "MODE_TRACKING",  GREEN),
    "MODE_ALEATOIRE":    ("Aléatoire",                  "aléatoire", "MODE_ALEATOIRE", AMBER),
    "MODE_MANUEL":       ("Manuel",                     "manuel",    "MODE_MANUEL",    PRIMARY_L),
    "MODE_MANUEL_FRONT": ("Manuel : avancer",           "avancer",   "MODE_MANUEL",    PRIMARY_L),
    "MODE_MANUEL_BACK":  ("Manuel : reculer",           "reculer",   "MODE_MANUEL",    PRIMARY_L),
    "MODE_MANUEL_LEFT":  ("Manuel : pivoter à gauche",  "pivot G",   "MODE_MANUEL",    PRIMARY_L),
    "MODE_MANUEL_RIGHT": ("Manuel : pivoter à droite",  "pivot D",   "MODE_MANUEL",    PRIMARY_L),
}

########################################################################
# Outils
########################################################################
UI_FONT = "DejaVu Sans"


def init_fonts():
    """Choisit la première police disponible (Segoe UI n'existe pas sous Linux)."""
    global UI_FONT
    families = set(QFontDatabase().families())
    for name in ("Segoe UI", "Inter", "Roboto", "Ubuntu", "Noto Sans", "DejaVu Sans"):
        if name in families:
            UI_FONT = name
            return
    UI_FONT = QApplication.font().family()


def font(size=10.0, bold=False, spacing=0.0):
    f = QFont(UI_FONT)
    f.setPointSizeF(float(size))
    f.setBold(bold)
    if spacing:
        f.setLetterSpacing(QFont.AbsoluteSpacing, spacing)
    return f


def apply_theme(app):
    init_fonts()
    app.setFont(font(10))
    app.setStyleSheet(QSS % PALETTE)


def text_width(fm, text):
    fn = getattr(fm, "horizontalAdvance", None) or fm.width
    return fn(text)


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def ros_image_to_qimage(msg):
    """Convertit un sensor_msgs/Image en QImage (copie indépendante du buffer ROS)."""
    w, h = msg.width, msg.height
    enc = (msg.encoding or "").lower()
    data = bytes(msg.data)
    gray = enc in ("mono8", "8uc1")
    step = msg.step or (w if gray else w * 3)
    if not enc and step < w * 3:
        gray = True

    if gray:
        return QImage(data, w, h, step, QImage.Format_Grayscale8).copy()
    if enc == "rgb8":
        return QImage(data, w, h, step, QImage.Format_RGB888).copy()
    # bgr8 (ou encodage inconnu) : c'est ce que produit OpenCV
    fmt_bgr = getattr(QImage, "Format_BGR888", None)
    if fmt_bgr is not None:
        return QImage(data, w, h, step, fmt_bgr).copy()
    return QImage(data, w, h, step, QImage.Format_RGB888).rgbSwapped()


########################################################################
# Petits widgets réutilisables
########################################################################
class Tag(QLabel):
    """QLabel qui ne réapplique sa feuille de style que si la couleur change."""

    def __init__(self, text="", size=10, bold=False, color=TEXT, spacing=0.0):
        super().__init__(text)
        self.setFont(font(size, bold, spacing))
        self._color = None
        self.set_color(color)

    def set_color(self, color):
        if color != self._color:
            self._color = color
            self.setStyleSheet("color: %s; background: transparent;" % color)

    def set_text(self, text):
        if text != self.text():
            self.setText(text)


class Pill(QLabel):
    STYLES = {
        "ok": (GREEN, "#e3f8f1"),
        "warn": ("#b97a00", "#fff3d6"),
        "bad": (RED, "#fde6ea"),
        "none": (MUTED, "#eceff5"),
    }

    def __init__(self, text=""):
        super().__init__(text)
        self.setFont(font(10, True))
        self._kind = None
        self.set_state("none", text)

    def set_state(self, kind, text):
        if text != self.text():
            self.setText(text)
        if kind != self._kind:
            self._kind = kind
            fg, bg = self.STYLES[kind]
            self.setStyleSheet("color: %s; background: %s; border-radius: 10px; "
                               "padding: 6px 14px;" % (fg, bg))


class StatusRow(QWidget):
    """Une ligne « pastille + nom + état » pour la carte des liaisons."""

    def __init__(self, label):
        super().__init__()
        h = QHBoxLayout(self)
        h.setContentsMargins(0, 0, 0, 0)
        h.setSpacing(8)
        self.dot = Tag("●", 10, False, GREY)
        self.name = Tag(label, 9, True, SB_TEXT)
        self.state = Tag("—", 9, False, SB_MUTED)
        h.addWidget(self.dot)
        h.addWidget(self.name)
        h.addStretch()
        h.addWidget(self.state)

    def set_state(self, ok, text):
        color = GREEN if ok is True else (RED if ok is False else AMBER)
        self.dot.set_color(color)
        self.state.set_color(color)
        self.state.set_text(text)


class MetricBar(QWidget):
    """Libellé + valeur + barre. Dessiné à la main : pas de feuille de style à recalculer."""

    def __init__(self, caption, maxval, color=PRIMARY, zone=None):
        super().__init__()
        self.caption = caption
        self.maxval = float(maxval)
        self.zone = zone
        self.raw = 0
        self.color = color
        self.text = "--"
        self._sig = None
        self.setFixedHeight(38)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)

    def set_value(self, raw, color, text):
        sig = (raw, color, text)
        if sig != self._sig:
            self._sig = sig
            self.raw, self.color, self.text = raw, color, text
            self.update()

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        w = self.width()
        p.setFont(font(9.5, False))
        p.setPen(QColor(TEXT))
        p.drawText(QRectF(0, 0, w, 18), Qt.AlignLeft | Qt.AlignVCenter, self.caption)
        p.setFont(font(10.5, True))
        p.setPen(QColor(self.color))
        p.drawText(QRectF(0, 0, w, 18), Qt.AlignRight | Qt.AlignVCenter, self.text)

        track = QRectF(0, 25, w, 8)
        p.setPen(Qt.NoPen)
        p.setBrush(QColor(TRACK_BG))
        p.drawRoundedRect(track, 4, 4)
        if self.zone:
            x0 = w * self.zone[0] / self.maxval
            x1 = w * self.zone[1] / self.maxval
            band = QColor(GREEN)
            band.setAlpha(60)
            p.setBrush(band)
            p.drawRect(QRectF(x0, 25, x1 - x0, 8))
        frac = clamp(abs(self.raw) / self.maxval, 0.0, 1.0)
        if frac > 0:
            p.setBrush(QColor(self.color))
            p.drawRoundedRect(QRectF(0, 25, max(8.0, w * frac), 8), 4, 4)


class RobotView(QWidget):
    """Vue de dessus : faisceaux des capteurs (couleur = état) et sens/vitesse des roues."""

    def __init__(self):
        super().__init__()
        self.setMinimumHeight(176)
        self._data = None
        self.states = ("none", "none", "none")
        self.speed_l = 0
        self.speed_r = 0

    def set_data(self, fl, fr, rear, speed_l, speed_r):
        data = (fl, fr, rear, speed_l, speed_r)
        if data != self._data:
            self._data = data
            self.states = (fl, fr, rear)
            self.speed_l, self.speed_r = speed_l, speed_r
            self.update()

    def _beam(self, p, cx, cy, radius, start, span, state):
        color = QColor(STATE_COLOR[state])
        fill = QColor(color)
        fill.setAlpha(80 if state != "none" else 40)
        pen = QPen(color, 2.5 if state == "bad" else 1.5)
        if state == "none":
            pen.setStyle(Qt.DashLine)
        p.setPen(pen)
        p.setBrush(fill)
        p.drawPie(QRectF(cx - radius, cy - radius, 2 * radius, 2 * radius),
                  int(start * 16), int(span * 16))

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        W, H = float(self.width()), float(self.height())
        legend_h = 22.0
        area_h = H - legend_h
        cx, cy = W / 2.0, area_h / 2.0

        body_w = min(W * 0.28, 92.0)
        body_h = min(area_h * 0.42, 104.0)
        body = QRectF(cx - body_w / 2, cy - body_h / 2, body_w, body_h)
        radius = max(20.0, min(area_h / 2.0 - body_h / 2.0 - 2.0, 62.0))

        fl, fr, rear = self.states
        self._beam(p, cx - body_w * 0.2, body.top(), radius, 96, 40, fl)
        self._beam(p, cx + body_w * 0.2, body.top(), radius, 44, 40, fr)
        self._beam(p, cx, body.bottom(), radius, 245, 50, rear)

        # roues : la barre part du milieu, vers le haut si le robot avance
        ww, wh, gap = 15.0, body_h * 0.72, 5.0
        wheels = ((QRectF(body.left() - gap - ww, cy - wh / 2, ww, wh), self.speed_l, PRIMARY, "G"),
                  (QRectF(body.right() + gap, cy - wh / 2, ww, wh), self.speed_r, C_RIGHT, "D"))
        for rect, spd, color, name in wheels:
            p.setPen(Qt.NoPen)
            p.setBrush(QColor(TRACK_BG))
            p.drawRoundedRect(rect, 4, 4)
            frac = clamp(spd / float(MAX_RPM), -1.0, 1.0)
            if abs(frac) > 0.01:
                half = rect.height() / 2.0
                if frac > 0:
                    fill = QRectF(rect.left(), rect.center().y() - half * frac, rect.width(), half * frac)
                else:
                    fill = QRectF(rect.left(), rect.center().y(), rect.width(), half * -frac)
                p.setBrush(QColor(color))
                p.drawRoundedRect(fill, 3, 3)
            p.setFont(font(8, True))
            p.setPen(QColor(MUTED))
            p.drawText(QRectF(rect.left() - 6, rect.bottom() + 2, rect.width() + 12, 14),
                       Qt.AlignCenter, name)

        # châssis
        p.setPen(QPen(QColor("#c9d0e0"), 1.5))
        p.setBrush(QColor("#f7f8fc"))
        p.drawRoundedRect(body, 14, 14)
        p.setPen(Qt.NoPen)
        p.setBrush(QColor(PRIMARY))
        p.drawPolygon(QPolygonF([QPointF(cx, body.top() + 8), QPointF(cx - 7, body.top() + 20),
                                 QPointF(cx + 7, body.top() + 20)]))
        p.setFont(font(7.5, False))
        p.setPen(QColor(MUTED))
        p.drawText(QRectF(body.left(), body.top() + 22, body.width(), 14), Qt.AlignCenter, "avant")
        p.drawText(QRectF(body.left(), body.bottom() - 20, body.width(), 14), Qt.AlignCenter, "arrière")

        # légende
        p.setFont(font(8, False))
        fm = p.fontMetrics()
        items = (("libre", GREEN), ("proche", AMBER), ("obstacle", RED))
        total = sum(text_width(fm, t) + 24 for t, _c in items) - 10
        x, y = (W - total) / 2.0, H - 8
        for label, color in items:
            p.setPen(Qt.NoPen)
            p.setBrush(QColor(color))
            p.drawEllipse(QPointF(x + 4, y - 4), 4, 4)
            p.setPen(QColor(MUTED))
            p.drawText(QPointF(x + 13, y), label)
            x += text_width(fm, label) + 24


class SpeedPlot(QWidget):
    """Courbe des vitesses mesurées (moteur gauche / droit), avec marques des ordres envoyés."""

    def __init__(self):
        super().__init__()
        self.setMinimumHeight(170)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.left = deque()
        self.right = deque()
        self.events = deque()
        self.ref = None
        self.paused = False
        self._frozen = 0.0

    # -- données ---------------------------------------------------------
    def add(self, side, value, t):
        dq = self.left if side == "left" else self.right
        dq.append((t, value))
        while dq and t - dq[0][0] > PLOT_KEEP_S:
            dq.popleft()

    def add_event(self, label):
        t = time.monotonic()
        self.events.append((t, label))
        while self.events and t - self.events[0][0] > PLOT_KEEP_S:
            self.events.popleft()

    def clear(self):
        self.left.clear()
        self.right.clear()
        self.events.clear()
        self.update()

    def set_paused(self, flag):
        self.paused = flag
        if flag:
            self._frozen = time.monotonic()
        self.update()

    def export_csv(self, path):
        stamps = [t for t, _ in self.left] + [t for t, _ in self.right] + [t for t, _ in self.events]
        if not stamps:
            return 0
        t_ref = min(stamps)
        rows = [(t, v, "", "") for t, v in self.left]
        rows += [(t, "", v, "") for t, v in self.right]
        rows += [(t, "", "", label) for t, label in self.events]
        rows.sort(key=lambda r: r[0])
        with open(path, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["temps_s", "moteur_gauche_rpm", "moteur_droit_rpm", "ordre"])
            for t, lv, rv, ev in rows:
                w.writerow(["%.3f" % (t - t_ref), lv, rv, ev])
        return len(rows)

    # -- dessin ----------------------------------------------------------
    @staticmethod
    def _window(dq, t0):
        out = []
        for item in reversed(dq):
            if item[0] < t0:
                break
            out.append(item)
        out.reverse()
        return out

    def _path(self, pts, plot, t0, ymax):
        path = QPainterPath()
        for i, (t, v) in enumerate(pts):
            x = plot.left() + (t - t0) / PLOT_WINDOW_S * plot.width()
            y = plot.center().y() - (v / ymax) * (plot.height() / 2.0)
            if i == 0:
                path.moveTo(x, y)
            else:
                path.lineTo(x, y)
        return path

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor(CARD))
        W, H = self.width(), self.height()
        ml, mr, mt, mb = 46, 14, 12, 26
        plot = QRectF(ml, mt, max(10, W - ml - mr), max(10, H - mt - mb))

        now = self._frozen if self.paused else time.monotonic()
        t0 = now - PLOT_WINDOW_S
        pl = self._window(self.left, t0)
        pr = self._window(self.right, t0)

        peak = max([abs(v) for _, v in pl] + [abs(v) for _, v in pr] +
                   [abs(self.ref) if self.ref else 0, 100])
        ymax = ceil(peak * 1.12 / 100.0) * 100.0

        # grille
        p.setFont(font(8, False))
        for k in range(-2, 3):
            val = ymax * k / 2.0
            y = plot.center().y() - (val / ymax) * (plot.height() / 2.0)
            p.setPen(QPen(QColor("#c9d0e0" if k == 0 else "#e6eaf2"), 1.4 if k == 0 else 1))
            p.drawLine(QPointF(plot.left(), y), QPointF(plot.right(), y))
            p.setPen(QColor(MUTED))
            p.drawText(QRectF(0, y - 8, ml - 6, 16), Qt.AlignRight | Qt.AlignVCenter, "%d" % val)
        for k in range(0, 5):
            sec = -PLOT_WINDOW_S + k * PLOT_WINDOW_S / 4.0
            x = plot.left() + (sec + PLOT_WINDOW_S) / PLOT_WINDOW_S * plot.width()
            p.setPen(QPen(QColor("#eef1f6"), 1))
            p.drawLine(QPointF(x, plot.top()), QPointF(x, plot.bottom()))
            p.setPen(QColor(MUTED))
            label = "0 s" if k == 4 else "%d s" % sec
            p.drawText(QRectF(x - 40, plot.bottom() + 5, 80, 16), Qt.AlignCenter, label)

        # consigne max envoyée
        if self.ref:
            p.setPen(QPen(QColor(GREY), 1.2, Qt.DashLine))
            for sign in (1, -1):
                y = plot.center().y() - sign * (self.ref / ymax) * (plot.height() / 2.0)
                p.drawLine(QPointF(plot.left(), y), QPointF(plot.right(), y))

        p.setClipRect(plot)
        # ordres envoyés
        for t, label in self.events:
            if t0 <= t <= now:
                x = plot.left() + (t - t0) / PLOT_WINDOW_S * plot.width()
                p.setPen(QPen(QColor(GREY), 1, Qt.DotLine))
                p.drawLine(QPointF(x, plot.top()), QPointF(x, plot.bottom()))
                p.setPen(QColor(MUTED))
                p.setFont(font(8, True))
                p.drawText(QPointF(x + 4, plot.top() + 12), label)
        # courbes
        p.setBrush(Qt.NoBrush)
        for pts, color in ((pl, PRIMARY), (pr, C_RIGHT)):
            if len(pts) > 1:
                p.setPen(QPen(QColor(color), 2, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
                p.drawPath(self._path(pts, plot, t0, ymax))
        p.setClipping(False)

        if not pl and not pr:
            p.setPen(QColor(MUTED))
            p.setFont(font(10, False))
            p.drawText(plot.adjusted(20, 0, -20, 0), Qt.AlignCenter | Qt.TextWordWrap,
                       "En attente des vitesses du robot\n(/motor/speed_left et /motor/speed_right)")

        # légende (sur fond blanc pour rester lisible par-dessus la grille)
        p.setFont(font(9, True))
        fm = p.fontMetrics()
        items = [("Moteur gauche", PRIMARY, False), ("Moteur droit", C_RIGHT, False)]
        if self.ref:
            items.append(("vitesse max envoyée (±%d)" % self.ref, GREY, True))
        total = sum(24 + text_width(fm, name) + 18 for name, _c, _d in items) - 8
        box = QRectF(plot.left() + 4, plot.bottom() - 24, total + 12, 20)
        p.setPen(Qt.NoPen)
        p.setBrush(QColor(255, 255, 255, 235))
        p.drawRoundedRect(box, 6, 6)
        x, y = box.left() + 8, box.bottom() - 6
        for name, color, dashed in items:
            p.setPen(QPen(QColor(color), 1.5 if dashed else 3,
                          Qt.DashLine if dashed else Qt.SolidLine, Qt.RoundCap))
            p.drawLine(QPointF(x, y - 4), QPointF(x + 18, y - 4))
            p.setPen(QColor(MUTED if dashed else TEXT))
            p.drawText(QPointF(x + 24, y), name)
            x += 24 + text_width(fm, name) + 18
        if self.paused:
            p.setPen(QColor(AMBER))
            p.setFont(font(10, True))
            p.drawText(QRectF(plot.left(), plot.top(), plot.width() - 8, 20),
                       Qt.AlignRight | Qt.AlignVCenter, "En pause")


class VideoLabel(QLabel):
    def __init__(self):
        super().__init__()
        self.setObjectName("video")
        self.setAlignment(Qt.AlignCenter)
        self.setWordWrap(True)
        self.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
        self.setMinimumSize(120, 90)
        self._pix = None

    def show_pixmap(self, pix):
        self._pix = pix
        self._rescale()

    def show_message(self, text):
        self._pix = None
        self.setPixmap(QPixmap())
        self.setText(text)

    def _rescale(self):
        if self._pix is not None:
            self.setPixmap(self._pix.scaled(self.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))

    def resizeEvent(self, ev):
        super().resizeEvent(ev)
        self._rescale()


class VideoPanel(QFrame):
    def __init__(self, title, accent, waiting_text):
        super().__init__()
        self.setObjectName("panel")
        self.waiting_text = waiting_text
        v = QVBoxLayout(self)
        v.setContentsMargins(14, 12, 14, 14)
        v.setSpacing(8)
        head = QHBoxLayout()
        head.setSpacing(8)
        head.addWidget(Tag("●", 10, False, accent))
        head.addWidget(Tag(title, 11, True, TEXT))
        head.addStretch()
        self.info = Tag("", 9, False, MUTED)
        head.addWidget(self.info)
        self.view = VideoLabel()
        self.view.show_message(waiting_text)
        v.addLayout(head)
        v.addWidget(self.view, 1)
        self._frames = 0
        self._t_fps = time.monotonic()
        self._last = 0.0
        self._size = ""

    def show_image(self, pix, width, height):
        self.view.show_pixmap(pix)
        self._frames += 1
        self._last = time.monotonic()
        self._size = "%d×%d" % (width, height)

    def tick(self, now):
        if self._last and now - self._last > STALE_S:
            self._last = 0.0
            self.view.show_message("Flux interrompu. Plus d'image depuis %d s." % STALE_S)
            self.info.set_text("")
        dt = now - self._t_fps
        if dt >= 1.0:
            if self._last:
                self.info.set_text("%s, %d im/s" % (self._size, round(self._frames / dt)))
            self._frames = 0
            self._t_fps = now


########################################################################
# Thread ROS2
########################################################################
class ROS2Thread(QtCore.QThread):
    image_received = QtCore.pyqtSignal(object)
    mask_received = QtCore.pyqtSignal(object)
    sensor_received = QtCore.pyqtSignal(str, str)
    motor_received = QtCore.pyqtSignal(str, str)
    listeners_changed = QtCore.pyqtSignal(int)

    def __init__(self, args=None):
        super().__init__()
        rclpy.init(args=args)
        self.node = rclpy.create_node('PC_HOST_Node')
        self._running = True
        self._t_img = 0.0
        self._t_mask = 0.0

        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        qos_data = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        n = self.node
        n.create_subscription(Image, '/camera/src_frame', self._on_image, qos_profile)
        n.create_subscription(Image, '/camera/src_green_black', self._on_mask, qos_profile)
        for topic, key in (('/sensor/dist_back', 'dist_back'),
                           ('/sensor/IR_gauche', 'IR_gauche'),
                           ('/sensor/IR_droit', 'IR_droit')):
            n.create_subscription(String, topic, partial(self._on_sensor, key), qos_profile)
        for topic, key in (('/motor/speed_left', 'speed_left'),
                           ('/motor/speed_right', 'speed_right')):
            n.create_subscription(String, topic, partial(self._on_motor, key), qos_profile)
        for topic, key in (('/camera/bary_x', 'bary_x'),
                           ('/camera/surface', 'surface')):
            n.create_subscription(String, topic, partial(self._on_sensor, key), qos_data)

        self.publisher_move = n.create_publisher(String, '/command/move', 10)
        self.publisher_vitesse = n.create_publisher(String, '/command/vitesse', 10)

    # -- callbacks ROS (exécutés dans ce thread) -------------------------
    def _on_image(self, msg):
        now = time.monotonic()
        if now - self._t_img >= MIN_FRAME_INTERVAL:
            self._t_img = now
            self.image_received.emit(msg)

    def _on_mask(self, msg):
        now = time.monotonic()
        if now - self._t_mask >= MIN_FRAME_INTERVAL:
            self._t_mask = now
            self.mask_received.emit(msg)

    def _on_sensor(self, key, msg):
        self.sensor_received.emit(key, msg.data)

    def _on_motor(self, key, msg):
        self.motor_received.emit(key, msg.data)

    # -- publication -----------------------------------------------------
    def publish_command(self, command):
        msg = String()
        msg.data = command
        self.publisher_move.publish(msg)

    def publish_vitesse(self, vitesse):
        msg = String()
        msg.data = str(vitesse)
        self.publisher_vitesse.publish(msg)

    # -- boucle ----------------------------------------------------------
    def run(self):
        last_check, last_count = 0.0, None
        while self._running and rclpy.ok():
            rclpy.spin_once(self.node, timeout_sec=0.01)
            now = time.monotonic()
            if now - last_check > 0.5:
                last_check = now
                try:
                    count = self.publisher_move.get_subscription_count()
                except Exception:
                    count = -1
                if count != last_count:
                    last_count = count
                    self.listeners_changed.emit(count)
        # nettoyage dans le thread qui fait tourner rclpy : pas de course avec spin_once
        try:
            self.node.destroy_node()
        except Exception:
            pass
        try:
            rclpy.shutdown()
        except Exception:
            pass

    def stop(self):
        self._running = False


########################################################################
# Fenêtre principale
########################################################################
def ir_state(v):
    if v is None:
        return "none"
    return "bad" if v > IR_DANGER else ("warn" if v > IR_WARN else "ok")


def dist_state(v):
    if v is None:
        return "none"
    return "bad" if v < DIST_DANGER else ("warn" if v < DIST_WARN else "ok")


class MainWindow(QMainWindow):

    def __init__(self, args=None):
        super().__init__()
        self.setWindowTitle("Robot mobile ROS2 — Interface de contrôle")
        self.setMinimumWidth(1180)
        self.resize(1400, 860)

        self.values = {}          # dernière valeur reçue par clé
        self.stamp = {}           # instant de la dernière réception par clé
        self.listeners = -1       # nombre d'abonnés à /command/move (-1 = inconnu)
        self.speed_sent = None

        central = QWidget()
        central.setObjectName("root")
        self.setCentralWidget(central)
        shell = QHBoxLayout(central)
        shell.setContentsMargins(0, 0, 0, 0)
        shell.setSpacing(0)
        shell.addWidget(self._build_sidebar())
        shell.addWidget(self._build_content(), 1)
        self.statusBar().setSizeGripEnabled(False)

        # Espace = STOP : aucun bouton ne doit garder le focus clavier
        for b in self.findChildren(QPushButton):
            b.setFocusPolicy(Qt.NoFocus)
        self.slider.setFocusPolicy(Qt.NoFocus)
        self._setup_shortcuts()
        self._on_slider(self.slider.value())

        # ── ROS2 : tout est prêt côté interface avant de démarrer le thread ──
        self.ros_thread = ROS2Thread(args)
        self.ros_thread.image_received.connect(self.on_image)
        self.ros_thread.mask_received.connect(self.on_mask)
        self.ros_thread.sensor_received.connect(self.on_sensor)
        self.ros_thread.motor_received.connect(self.on_motor)
        self.ros_thread.listeners_changed.connect(self.on_listeners)
        self.ros_thread.start()

        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(50)
        self.refresh()

    # ====================================================================
    # Barre latérale : toutes les commandes
    # ====================================================================
    def _build_sidebar(self):
        bar = QFrame()
        bar.setObjectName("sidebar")
        bar.setFixedWidth(280)
        v = QVBoxLayout(bar)
        v.setContentsMargins(20, 18, 20, 16)
        v.setSpacing(8)

        brand = QHBoxLayout()
        brand.setSpacing(12)
        logo = QLabel("R2")
        logo.setObjectName("logo")
        logo.setFixedSize(42, 42)
        logo.setAlignment(Qt.AlignCenter)
        tbox = QVBoxLayout()
        tbox.setSpacing(0)
        tbox.addWidget(Tag("Robot ROS2", 14, True, SB_TEXT))
        tbox.addWidget(Tag("Poste de contrôle", 9, False, SB_MUTED))
        brand.addWidget(logo)
        brand.addLayout(tbox)
        brand.addStretch()
        v.addLayout(brand)
        v.addSpacing(6)
        v.addWidget(Tag("Mode", 10, True, SB_MUTED))
        self.mode_buttons = {}
        for cmd, label, accent in (("MODE_TRACKING", "Tracking", "track"),
                                   ("MODE_ALEATOIRE", "Aléatoire", "alea"),
                                   ("MODE_MANUEL", "Manuel", "manuel")):
            b = QPushButton("●  " + label)
            b.setCheckable(True)
            b.setProperty("role", "mode")
            b.setProperty("accent", accent)
            b.setCursor(Qt.PointingHandCursor)
            b.clicked.connect(partial(self._click, cmd))
            self.mode_buttons[cmd] = b
            v.addWidget(b)

        v.addSpacing(2)
        dir_row = QHBoxLayout()
        dir_row.addWidget(Tag("Direction", 10, True, SB_MUTED))
        dir_row.addStretch()
        dir_row.addWidget(Tag("flèches et espace", 8.5, False, SB_MUTED))
        v.addLayout(dir_row)
        v.addLayout(self._build_dpad())

        v.addSpacing(2)
        v.addWidget(Tag("Vitesse", 10, True, SB_MUTED))
        v.addLayout(self._build_speed())

        v.addStretch()
        v.addWidget(self._build_links())
        return bar

    def _build_dpad(self):
        grid = QGridLayout()
        grid.setSpacing(6)

        def dbtn(symbol, cmd, tip, name=None):
            b = QPushButton(symbol)
            b.setToolTip(tip)
            b.setFixedSize(60, 44)
            b.setCursor(Qt.PointingHandCursor)
            if name:
                b.setObjectName(name)
            else:
                b.setProperty("role", "dpad")
            b.clicked.connect(partial(self._click, cmd))
            return b

        grid.addWidget(dbtn("↑", "MODE_MANUEL_FRONT", "Avancer (flèche haut)"), 0, 1)
        grid.addWidget(dbtn("←", "MODE_MANUEL_LEFT", "Pivoter à gauche (flèche gauche)"), 1, 0)
        grid.addWidget(dbtn("■", "MODE_STOP", "Stop (espace)", "stopBtn"), 1, 1)
        grid.addWidget(dbtn("→", "MODE_MANUEL_RIGHT", "Pivoter à droite (flèche droite)"), 1, 2)
        grid.addWidget(dbtn("↓", "MODE_MANUEL_BACK", "Reculer (flèche bas)"), 2, 1)
        wrap = QHBoxLayout()
        wrap.addStretch()
        wrap.addLayout(grid)
        wrap.addStretch()
        return wrap

    def _build_speed(self):
        box = QVBoxLayout()
        box.setSpacing(6)

        self.slider = QSlider(Qt.Horizontal)
        self.slider.setRange(0, MAX_RPM)
        self.slider.setValue(SPEED_DEFAULT)
        self.slider.setCursor(Qt.PointingHandCursor)
        self.slider.valueChanged.connect(self._on_slider)

        row = QHBoxLayout()
        self.lbl_speed = Tag(str(SPEED_DEFAULT), 22, True, SB_TEXT)
        unit = Tag("RPM", 9, True, SB_MUTED)
        unit.setAlignment(Qt.AlignBottom)
        row.addWidget(self.lbl_speed)
        row.addWidget(unit)
        row.addStretch()

        self.btn_send = QPushButton("Envoyer")
        self.btn_send.setObjectName("sendBtn")
        self.btn_send.setCursor(Qt.PointingHandCursor)
        self.btn_send.clicked.connect(self.send_speed)

        box.addWidget(self.slider)
        box.addLayout(row)
        box.addWidget(self.btn_send)
        return box

    def _build_links(self):
        card = QFrame()
        card.setObjectName("sbCard")
        v = QVBoxLayout(card)
        v.setContentsMargins(14, 10, 14, 10)
        v.setSpacing(6)
        v.addWidget(Tag("Liaisons", 10, True, SB_MUTED))
        self.row_stm_data = StatusRow("STM32 · données")
        self.row_stm_cmd = StatusRow("STM32 · ordres")
        self.row_rpi = StatusRow("RPi · caméra")
        v.addWidget(self.row_stm_data)
        v.addWidget(self.row_stm_cmd)
        v.addWidget(self.row_rpi)
        return card

    # ====================================================================
    # Zone principale : ordre courant, vidéos, courbe, télémétrie
    # ====================================================================
    def _build_content(self):
        page = QWidget()
        page.setObjectName("content")
        v = QVBoxLayout(page)
        v.setContentsMargins(20, 18, 20, 14)
        v.setSpacing(14)

        v.addWidget(self._build_strip())

        body = QHBoxLayout()
        body.setSpacing(14)

        left = QVBoxLayout()
        left.setSpacing(14)
        videos = QHBoxLayout()
        videos.setSpacing(14)
        self.video_rgb = VideoPanel(
            "Flux RGB", PRIMARY,
            "Aucune image reçue.\nVérifie que le nœud caméra de la RPi publie /camera/src_frame.")
        self.video_mask = VideoPanel(
            "Détection du vert", GREEN,
            "Aucune image reçue.\nVérifie que le nœud caméra de la RPi publie /camera/src_green_black.")
        videos.addWidget(self.video_rgb, 1)
        videos.addWidget(self.video_mask, 1)
        left.addLayout(videos, 5)
        left.addWidget(self._build_plot_card(), 4)

        body.addLayout(left, 1)
        body.addWidget(self._build_telemetry())
        v.addLayout(body, 1)
        return page

    def _build_strip(self):
        strip = QFrame()
        strip.setObjectName("panel")
        strip.setFixedHeight(62)
        h = QHBoxLayout(strip)
        h.setContentsMargins(20, 0, 16, 0)
        h.setSpacing(14)
        h.addWidget(Tag("Dernier ordre envoyé", 10, False, MUTED))
        self.banner = Tag("Aucun pour l'instant", 16, True, MUTED)
        h.addWidget(self.banner)
        h.addStretch()
        self.alert = Pill("Capteurs : pas de données")
        h.addWidget(self.alert, 0, Qt.AlignVCenter)
        return strip

    def _build_plot_card(self):
        card = QFrame()
        card.setObjectName("panel")
        v = QVBoxLayout(card)
        v.setContentsMargins(14, 12, 14, 12)
        v.setSpacing(8)

        head = QHBoxLayout()
        head.setSpacing(8)
        head.addWidget(Tag("Vitesse des moteurs (RPM)", 11, True, TEXT))
        head.addStretch()
        self.btn_pause = QPushButton("Pause")
        btn_clear = QPushButton("Effacer")
        btn_png = QPushButton("PNG")
        btn_csv = QPushButton("CSV")
        btn_png.setToolTip("Enregistrer la courbe en image")
        btn_csv.setToolTip("Exporter les mesures (2 dernières minutes) en fichier CSV")
        btn_clear.setToolTip("Effacer la courbe avant un nouvel essai")
        for b in (self.btn_pause, btn_clear, btn_png, btn_csv):
            b.setProperty("role", "tool")
            b.setCursor(Qt.PointingHandCursor)
            b.setSizePolicy(QSizePolicy.Fixed, QSizePolicy.Fixed)
            head.addWidget(b)
        self.plot = SpeedPlot()
        self.btn_pause.clicked.connect(self.toggle_pause)
        btn_clear.clicked.connect(self.plot.clear)
        btn_png.clicked.connect(self.save_png)
        btn_csv.clicked.connect(self.save_csv)

        v.addLayout(head)
        v.addWidget(self.plot, 1)
        return card

    def _build_telemetry(self):
        card = QFrame()
        card.setObjectName("panel")
        card.setFixedWidth(324)
        v = QVBoxLayout(card)
        v.setContentsMargins(18, 14, 18, 14)
        v.setSpacing(4)

        v.addWidget(Tag("État du robot", 11, True, TEXT))
        self.robot = RobotView()
        v.addWidget(self.robot)
        v.addSpacing(4)

        self.bar_ir_l = MetricBar("IR avant gauche", 3000)
        self.bar_ir_r = MetricBar("IR avant droit", 3000)
        self.bar_dist = MetricBar("Laser arrière", 2000)
        self.bar_mot_l = MetricBar("Moteur gauche", MAX_RPM, PRIMARY)
        self.bar_mot_r = MetricBar("Moteur droit", MAX_RPM, C_RIGHT)
        self.bar_bary = MetricBar("Barycentre X", IMG_W, GREEN, zone=TRACK_ZONE)
        self.bar_surf = MetricBar("Surface de l'objet", 480, GREEN)
        for w in (self.bar_ir_l, self.bar_ir_r, self.bar_dist):
            v.addWidget(w)
        v.addSpacing(6)
        for w in (self.bar_mot_l, self.bar_mot_r):
            v.addWidget(w)
        v.addSpacing(6)
        for w in (self.bar_bary, self.bar_surf):
            v.addWidget(w)
        v.addStretch()
        return card

    def _setup_shortcuts(self):
        for key, cmd in ((Qt.Key_Up, "MODE_MANUEL_FRONT"), (Qt.Key_Down, "MODE_MANUEL_BACK"),
                         (Qt.Key_Left, "MODE_MANUEL_LEFT"), (Qt.Key_Right, "MODE_MANUEL_RIGHT"),
                         (Qt.Key_Space, "MODE_STOP"), (Qt.Key_Escape, "MODE_STOP")):
            sc = QShortcut(QKeySequence(key), self)
            sc.setContext(Qt.ApplicationShortcut)
            sc.setAutoRepeat(False)        # maintenir la touche n'inonde pas /command/move
            sc.activated.connect(partial(self.send_command, cmd))

    # ====================================================================
    # Commandes
    # ====================================================================
    def _click(self, cmd, *_):
        self.send_command(cmd)

    def send_command(self, command):
        self.ros_thread.publish_command(command)
        print("[Commande envoyée] %s" % command)
        banner, short, button, color = ORDERS[command]
        for cmd, b in self.mode_buttons.items():
            b.setChecked(cmd == button)
        self.banner.set_text(banner)
        self.banner.set_color(color)
        self.plot.add_event(short)

    def _on_slider(self, value):
        self.lbl_speed.set_text(str(value))
        self._update_send_button()

    def _update_send_button(self):
        dirty = self.speed_sent != self.slider.value()
        self.btn_send.setText("Envoyer" if dirty else "En cours : %d RPM  ✓" % self.speed_sent)
        if self.btn_send.property("dirty") != dirty:
            self.btn_send.setProperty("dirty", dirty)
            self.btn_send.style().unpolish(self.btn_send)
            self.btn_send.style().polish(self.btn_send)

    def send_speed(self):
        value = self.slider.value()
        self.ros_thread.publish_vitesse(value)
        print("[Vitesse envoyée] %d" % value)
        self.speed_sent = value
        self.plot.ref = value
        self._update_send_button()

    # ====================================================================
    # Courbe : pause, export
    # ====================================================================
    def toggle_pause(self):
        self.plot.set_paused(not self.plot.paused)
        self.btn_pause.setText("Reprendre" if self.plot.paused else "Pause")

    def _default_path(self, ext):
        name = "courbe_vitesses_%s.%s" % (time.strftime("%Y%m%d_%H%M%S"), ext)
        return os.path.join(os.path.expanduser("~"), name)

    def save_png(self):
        path, _ = QFileDialog.getSaveFileName(self, "Enregistrer la courbe",
                                              self._default_path("png"), "Image PNG (*.png)")
        if path:
            ok = self.plot.grab().save(path)
            self.statusBar().showMessage(
                ("Courbe enregistrée : " if ok else "Échec de l'enregistrement : ") + path, 6000)

    def save_csv(self):
        path, _ = QFileDialog.getSaveFileName(self, "Exporter les mesures",
                                              self._default_path("csv"), "Fichier CSV (*.csv)")
        if path:
            try:
                n = self.plot.export_csv(path)
                self.statusBar().showMessage("%d mesures exportées : %s" % (n, path), 6000)
            except OSError as e:
                self.statusBar().showMessage("Échec de l'export : %s" % e, 8000)

    # ====================================================================
    # Réception ROS (slots, exécutés dans le thread de l'interface)
    # ====================================================================
    def on_motor(self, name, value):
        try:
            v = int(value)
        except ValueError:
            return
        now = time.monotonic()
        self.values[name] = v
        self.stamp[name] = now
        self.stamp["stm32"] = now
        self.plot.add("left" if name == "speed_left" else "right", v, now)

    def on_sensor(self, name, value):
        try:
            v = int(value)
        except ValueError:
            return
        now = time.monotonic()
        self.values[name] = v
        self.stamp[name] = now
        if name not in ("bary_x", "surface"):
            self.stamp["stm32"] = now

    def on_listeners(self, count):
        self.listeners = count

    def on_image(self, msg):
        try:
            qimg = ros_image_to_qimage(msg)
            self.video_rgb.show_image(QPixmap.fromImage(qimg), qimg.width(), qimg.height())
            self.stamp["camera"] = time.monotonic()
        except Exception as e:
            print("[Erreur RGB] %s" % e)

    def on_mask(self, msg):
        try:
            qimg = ros_image_to_qimage(msg).convertToFormat(QImage.Format_RGB32)
            pix = QPixmap.fromImage(qimg)
            self._draw_tracking_overlay(pix)
            self.video_mask.show_image(pix, qimg.width(), qimg.height())
            self.stamp["camera"] = time.monotonic()
        except Exception as e:
            print("[Erreur masque] %s" % e)

    def _draw_tracking_overlay(self, pix):
        """Trace le barycentre reçu et la zone « centré » sur le masque vert."""
        now = time.monotonic()
        bary = self.values.get("bary_x")
        surf = self.values.get("surface")
        if bary is None or not surf or now - self.stamp.get("bary_x", 0.0) > STALE_S:
            return
        w, h = pix.width(), pix.height()
        scale = w / float(IMG_W)
        thick = max(2, w // 160)
        p = QPainter(pix)
        zone = QColor(GREEN)
        zone.setAlpha(150)
        p.setPen(QPen(zone, max(1, thick - 1), Qt.DashLine))
        for edge in TRACK_ZONE:
            x = edge * scale
            p.drawLine(QPointF(x, 0), QPointF(x, h))
        p.setPen(QPen(QColor(AMBER), thick))
        p.drawLine(QPointF(bary, 0), QPointF(bary, h))
        p.end()

    # ====================================================================
    # Rafraîchissement de l'affichage (20 fois par seconde)
    # ====================================================================
    def refresh(self):
        now = time.monotonic()

        def fresh(key):
            return now - self.stamp.get(key, 0.0) <= STALE_S

        def val(key):
            return self.values.get(key) if fresh(key) else None

        ir_l, ir_r, dist = val("IR_gauche"), val("IR_droit"), val("dist_back")
        spd_l, spd_r = val("speed_left"), val("speed_right")
        bary, surf = val("bary_x"), val("surface")

        st_l, st_r, st_b = ir_state(ir_l), ir_state(ir_r), dist_state(dist)

        self.bar_ir_l.set_value(ir_l or 0, STATE_COLOR[st_l], "--" if ir_l is None else str(ir_l))
        self.bar_ir_r.set_value(ir_r or 0, STATE_COLOR[st_r], "--" if ir_r is None else str(ir_r))
        self.bar_dist.set_value(dist or 0, STATE_COLOR[st_b],
                                "--" if dist is None else "%d mm" % dist)
        self.bar_mot_l.set_value(spd_l or 0, PRIMARY if spd_l is not None else GREY,
                                 "--" if spd_l is None else "%+d RPM" % spd_l)
        self.bar_mot_r.set_value(spd_r or 0, C_RIGHT if spd_r is not None else GREY,
                                 "--" if spd_r is None else "%+d RPM" % spd_r)
        if bary is None:
            self.bar_bary.set_value(0, GREY, "--")
        else:
            inside = TRACK_ZONE[0] <= bary <= TRACK_ZONE[1]
            self.bar_bary.set_value(bary, GREEN if inside else AMBER, str(bary))
        if surf is None:
            self.bar_surf.set_value(0, GREY, "--")
        elif surf == 0:
            self.bar_surf.set_value(0, GREY, "aucun objet")
        else:
            self.bar_surf.set_value(surf, GREEN, str(surf))

        self.robot.set_data(st_l, st_r, st_b, spd_l or 0, spd_r or 0)

        # présence d'obstacle, en toutes lettres
        if ir_l is None and ir_r is None and dist is None:
            self.alert.set_state("none", "Capteurs : pas de données")
        else:
            bad = [name for name, st in (("avant gauche", st_l), ("avant droit", st_r),
                                         ("arrière", st_b)) if st == "bad"]
            if bad:
                self.alert.set_state("bad", "Obstacle : " + ", ".join(bad))
            elif "warn" in (st_l, st_r, st_b):
                self.alert.set_state("warn", "Obstacle proche")
            else:
                self.alert.set_state("ok", "Aucun obstacle")

        # liaisons
        self.row_stm_data.set_state(fresh("stm32"), "reçues" if fresh("stm32") else "aucune")
        if self.listeners > 0:
            self.row_stm_cmd.set_state(True, "à l'écoute")
        elif self.listeners == 0:
            self.row_stm_cmd.set_state(False, "aucun abonné")
        else:
            self.row_stm_cmd.set_state(None, "inconnu")
        cam = fresh("camera") or fresh("bary_x")
        self.row_rpi.set_state(cam, "active" if cam else "aucun flux")

        for panel in (self.video_rgb, self.video_mask):
            panel.tick(now)
        if not self.plot.paused:
            self.plot.update()

    # ====================================================================
    def closeEvent(self, event):
        # par sécurité, le robot ne doit pas rester en mouvement sans pilote
        try:
            self.ros_thread.publish_command("MODE_STOP")
        except Exception:
            pass
        QtCore.QThread.msleep(150)
        self.ros_thread.stop()
        self.ros_thread.wait(3000)
        event.accept()


########################################################################
def main(args=None):
    app = QApplication(sys.argv)
    apply_theme(app)
    window = MainWindow(args)
    window.show()
    # Ctrl+C dans le terminal ferme proprement la fenêtre (et envoie STOP)
    signal.signal(signal.SIGINT, lambda *_: window.close())
    sys.exit(app.exec_())


if __name__ == '__main__':
    main()
