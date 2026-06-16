from __future__ import annotations

import math
import socket
import struct
import sys
import threading
import time
from dataclasses import dataclass, field
from typing import Optional

import numpy as np

try:
    import openvr
    OPENVR_OK = True
except ImportError:
    OPENVR_OK = False
    print("[WARN] openvr не установлен — позиция HMD будет фиксированной")

from PyQt5.QtCore import Qt, QObject, QTimer, pyqtSignal
from PyQt5.QtGui import QFont
from PyQt5.QtWidgets import (
    QApplication, QComboBox, QDialog, QDialogButtonBox, QDoubleSpinBox,
    QFormLayout, QFrame, QGridLayout, QGroupBox, QHBoxLayout, QLabel,
    QMainWindow, QPushButton, QSlider, QTabWidget, QVBoxLayout, QWidget,
)

try:
    from PyQt5.QtOpenGL import QGLWidget
    from OpenGL.GL import (
        glClear, glClearColor, glEnable, glDisable, glBlendFunc,
        glViewport, glMatrixMode, glLoadIdentity, glPushMatrix, glPopMatrix,
        glTranslatef, glRotatef, glScalef, glColor3f, glColor4f, glBegin, glEnd,
        glVertex3f, glLineWidth, glPointSize,
        GL_COLOR_BUFFER_BIT, GL_DEPTH_BUFFER_BIT, GL_DEPTH_TEST,
        GL_PROJECTION, GL_MODELVIEW, GL_LINES, GL_QUADS, GL_POINTS, GL_BLEND,
        GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA,
    )
    from OpenGL.GLU import gluPerspective, gluLookAt, gluSphere, gluNewQuadric
    OPENGL_OK = True
except ImportError:
    OPENGL_OK = False
    print("[WARN] PyOpenGL не установлен — 3D визуализация недоступна")

TRACKER_UDP_PORT = 6969
DRIVER_UDP_HOST  = "127.0.0.1"
DRIVER_UDP_PORT  = 8765

TRACKER_ROLES = {
    1: "Грудь",
    2: "Лев. бедро",
    3: "Пр. бедро",
    4: "Лев. лодыжка",
    5: "Пр. лодыжка",
}

TRACKER_ROLES_FOR_GUI = {
    1: "Грудь",
    2: "Лев. колено",
    3: "Пр. колено",
    4: "Лев. лодыжка",
    5: "Пр. лодыжка",
}

DEFAULT_BODY = {
    "neck":        0.10,
    "upper_chest": 0.16,
    "chest":       0.16,
    "waist":       0.20,
    "hip":         0.04,
    "hips_width":  0.26,
    "upper_leg":   0.42,
    "lower_leg":   0.50,
    "foot":        0.05,
}

def quat_normalize(q: np.ndarray) -> np.ndarray:
    n = np.linalg.norm(q)
    return q / n if n > 1e-9 else np.array([1., 0., 0., 0.])

def quat_mul(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([
        aw*bw - ax*bx - ay*by - az*bz,
        aw*bx + ax*bw + ay*bz - az*by,
        aw*by - ax*bz + ay*bw + az*bx,
        aw*bz + ax*by - ay*bx + az*bw,
    ])

def quat_inv(q: np.ndarray) -> np.ndarray:
    return np.array([q[0], -q[1], -q[2], -q[3]])

def quat_rotate(q: np.ndarray, v) -> np.ndarray:
    v = np.asarray(v, dtype=float)
    qv = np.array([0.0, v[0], v[1], v[2]])
    r = quat_mul(quat_mul(q, qv), quat_inv(q))
    return r[1:]

def quat_yaw_only(q: np.ndarray) -> np.ndarray:
    w, x, y, z = q
    yaw = math.atan2(2.0 * (w*y + x*z), 1.0 - 2.0 * (y*y + z*z))
    half = yaw * 0.5
    return np.array([math.cos(half), 0.0, math.sin(half), 0.0])

_AXIS_REMAP_PRE = np.array([math.cos(-math.pi/4), 0., 0., math.sin(-math.pi/4)])

_SQ2 = math.sqrt(2) / 2

AXES_PRESETS = {
    "Без коррекции":                        np.array([ 1.,    0.,    0.,    0.   ]),

    "Rx+90":                                np.array([ _SQ2,  _SQ2,  0.,    0.   ]),
    "Rx-90":                                np.array([ _SQ2, -_SQ2,  0.,    0.   ]),
    "Ry+90":                                np.array([ _SQ2,  0.,    _SQ2,  0.   ]),
    "Ry-90":                                np.array([-_SQ2,  0.,    _SQ2,  0.   ]),
    "Rz+90":                                np.array([ _SQ2,  0.,    0.,    _SQ2 ]),
    "Rz-90":                                np.array([-_SQ2,  0.,    0.,    _SQ2 ]),

    "Rx180":                                np.array([ 0.,    1.,    0.,    0.   ]),
    "Ry180":                                np.array([ 0.,    0.,    1.,    0.   ]),
    "Rz180":                                np.array([ 0.,    0.,    0.,    1.   ]),

    "Rx+90 + Rz+90":                        np.array([ 0.5,   0.5,   0.5,   0.5  ]),
    "Rx+90 + Rz-90":                        np.array([-0.5,  -0.5,   0.5,   0.5  ]),
    "Ry+90 + Rz+90":                        np.array([ 0.5,  -0.5,   0.5,   0.5  ]),
    "Ry+90 + Rz-90":                        np.array([-0.5,  -0.5,  -0.5,   0.5  ]),
    "Ry-90 + Rz+90":                        np.array([-0.5,  -0.5,   0.5,  -0.5  ]),
    "Ry-90 + Rz-90":                        np.array([ 0.5,  -0.5,  -0.5,  -0.5  ]),
    "Rx+90 + Ry180":                        np.array([ 0.,    0.,    _SQ2, -_SQ2 ]),
    "Rx+90 + Ry180 + Rz+90":                np.array([ 0.5,  -0.5,   0.5,  -0.5  ]),
    "Rx+90 + Ry180 + Rz-90":                np.array([ 0.5,  -0.5,  -0.5,   0.5  ]),

    "Rx+90 + Rz+180 (трекер на боку)":      np.array([ 0.,    0.,    _SQ2,  _SQ2 ]),
    "Ry+90 + Rz+180":                       np.array([ 0.,   -_SQ2,  0.,    _SQ2 ]),
    "Ry-90 + Rz+180":                       np.array([ 0.,   -_SQ2,  0.,   -_SQ2 ]),
    "Ry+180 + Rz+90":                       np.array([ 0.,   -_SQ2,  _SQ2,  0.   ]),
    "Ry+180 + Rz-90":                       np.array([ 0.,   -_SQ2, -_SQ2,  0.   ]),
    "Rx+90 + Ry180 + Rz180":                np.array([ _SQ2, -_SQ2,  0.,    0.   ]),
}

_DEFAULT_CORRECTION = np.array([1., 0., 0., 0.])

@dataclass
class TrackerPacket:
    tracker_id: int
    qw: float
    qx: float
    qy: float
    qz: float

    _FMT  = "<BBBBffff"
    _SIZE = 21
    MAGIC = 0x56
    TYPE_ROTATION = 0x01

    @classmethod
    def parse(cls, raw: bytes) -> Optional["TrackerPacket"]:
        if len(raw) != cls._SIZE:
            return None
        magic, tid, ptype, _, qw, qx, qy, qz = struct.unpack(cls._FMT, raw[:20])
        if magic != cls.MAGIC or ptype != cls.TYPE_ROTATION:
            return None
        if not (1 <= tid <= 5):
            return None
        return cls(tid, qw, qx, qy, qz)

class DriverSender:
    _FMT = "<Bfffffff"

    def __init__(self, host=DRIVER_UDP_HOST, port=DRIVER_UDP_PORT):
        self._addr = (host, port)
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def send(self, tracker_id: int,
             pos: np.ndarray, quat: np.ndarray) -> None:
        try:
            pkt = struct.pack(
                self._FMT, tracker_id,
                float(pos[0]), float(pos[1]), float(pos[2]),
                float(quat[0]), float(quat[1]), float(quat[2]), float(quat[3]),
            )
            self._sock.sendto(pkt, self._addr)
        except OSError as e:
            print(f"[DriverSender] {e}")

    def close(self):
        self._sock.close()

class TrackerReceiver(threading.Thread):
    TIMEOUT_S = 2.0

    def __init__(self, port: int, signals: "Signals"):
        super().__init__(daemon=True)
        self._port    = port
        self._signals = signals
        self._sock    : Optional[socket.socket] = None
        self._running = True
        self._lock    = threading.Lock()

        self._quats     = {i: np.array([1., 0., 0., 0.]) for i in range(1, 6)}
        self._last_seen = {i: 0.0 for i in range(1, 6)}
        self._sender_ip = {i: "—" for i in range(1, 6)}
        self._connected = {i: False for i in range(1, 6)}

    def run(self):
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.bind(("0.0.0.0", self._port))
        self._sock.settimeout(0.5)
        print(f"[Receiver] listening on UDP :{self._port}")

        threading.Thread(target=self._timeout_watcher, daemon=True).start()

        while self._running:
            try:
                raw, addr = self._sock.recvfrom(64)
                if not hasattr(self, "_rx_count"):
                    self._rx_count = 0
                self._rx_count += 1
                if self._rx_count <= 5:
                    floats = struct.unpack("<ffff", raw[4:20]) if len(raw) >= 20 else ("?",)*4
                    print(f"[Receiver] {len(raw)}b from {addr[0]}: {raw.hex()}")
                    print(f"           floats(4..20): {[f'{v:.4f}' for v in floats]}")
                pkt = TrackerPacket.parse(raw)
                if pkt is None:
                    print(f"[Receiver] parse failed: {len(raw)} bytes (expected {TrackerPacket._SIZE})")
                    continue
                self._on_packet(pkt, addr[0])
            except socket.timeout:
                continue
            except OSError:
                break

    def _on_packet(self, pkt: TrackerPacket, ip: str):
        now = time.time()
        with self._lock:
            q = quat_normalize(np.array([pkt.qw, pkt.qx, pkt.qy, pkt.qz]))
            self._quats[pkt.tracker_id] = q
            self._last_seen[pkt.tracker_id] = now
            self._sender_ip[pkt.tracker_id] = ip
            was_connected = self._connected[pkt.tracker_id]
            self._connected[pkt.tracker_id] = True

        if not was_connected:
            self._signals.connection_changed.emit(pkt.tracker_id, True, ip)
        self._signals.rotation_received.emit(
            pkt.tracker_id, pkt.qw, pkt.qx, pkt.qy, pkt.qz)

    def _timeout_watcher(self):
        while self._running:
            time.sleep(0.5)
            now = time.time()
            with self._lock:
                for tid in range(1, 6):
                    if self._connected[tid] and (now - self._last_seen[tid]) > self.TIMEOUT_S:
                        self._connected[tid] = False
                        self._signals.connection_changed.emit(tid, False, "—")

    def get_quat(self, tid: int) -> np.ndarray:
        with self._lock:
            return self._quats[tid].copy()

    def is_connected(self, tid: int) -> bool:
        with self._lock:
            return self._connected[tid]

    def stop(self):
        self._running = False
        if self._sock:
            try: self._sock.close()
            except: pass

class HMDReader:

    def __init__(self):
        self._pos    = np.array([0., 1.7, 0.])
        self._quat   = np.array([1., 0., 0., 0.])
        self._lock   = threading.Lock()
        self._system = None
        self._ok     = False

        if OPENVR_OK:
            threading.Thread(target=self._init_loop, daemon=True).start()

    def _init_loop(self):
        for _ in range(30):
            try:
                openvr.init(openvr.VRApplication_Background)
                self._system = openvr.IVRSystem()
                self._ok = True
                print("[HMD] OpenVR connected")
                self._read_loop()
                return
            except Exception as e:
                time.sleep(2)
        print("[HMD] не удалось подключиться к SteamVR за 60 сек")

    def _read_loop(self):
        poses = (openvr.TrackedDevicePose_t * openvr.k_unMaxTrackedDeviceCount)()
        last_err = 0
        while True:
            try:
                self._system.getDeviceToAbsoluteTrackingPose(
                    openvr.TrackingUniverseStanding, 0.0, poses)
                hmd = poses[openvr.k_unTrackedDeviceIndex_Hmd]
                if hmd.bPoseIsValid:
                    m = hmd.mDeviceToAbsoluteTracking
                    pos = np.array([m[0][3], m[1][3], m[2][3]])
                    R = np.array([
                        [m[0][0], m[0][1], m[0][2]],
                        [m[1][0], m[1][1], m[1][2]],
                        [m[2][0], m[2][1], m[2][2]],
                    ])
                    q = self._matrix_to_quat(R)
                    with self._lock:
                        self._pos = pos
                        self._quat = q
            except Exception as e:
                if time.time() - last_err > 5:
                    print(f"[HMD] {e}")
                    last_err = time.time()
            time.sleep(1 / 120)

    @staticmethod
    def _matrix_to_quat(R: np.ndarray) -> np.ndarray:
        tr = R[0,0] + R[1,1] + R[2,2]
        if tr > 0:
            s = math.sqrt(tr + 1.0) * 2
            w = 0.25 * s
            x = (R[2,1] - R[1,2]) / s
            y = (R[0,2] - R[2,0]) / s
            z = (R[1,0] - R[0,1]) / s
        elif R[0,0] > R[1,1] and R[0,0] > R[2,2]:
            s = math.sqrt(1.0 + R[0,0] - R[1,1] - R[2,2]) * 2
            w = (R[2,1] - R[1,2]) / s
            x = 0.25 * s
            y = (R[0,1] + R[1,0]) / s
            z = (R[0,2] + R[2,0]) / s
        elif R[1,1] > R[2,2]:
            s = math.sqrt(1.0 + R[1,1] - R[0,0] - R[2,2]) * 2
            w = (R[0,2] - R[2,0]) / s
            x = (R[0,1] + R[1,0]) / s
            y = 0.25 * s
            z = (R[1,2] + R[2,1]) / s
        else:
            s = math.sqrt(1.0 + R[2,2] - R[0,0] - R[1,1]) * 2
            w = (R[1,0] - R[0,1]) / s
            x = (R[0,2] + R[2,0]) / s
            y = (R[1,2] + R[2,1]) / s
            z = 0.25 * s
        return quat_normalize(np.array([w, x, y, z]))

    def get(self):
        with self._lock:
            return self._pos.copy(), self._quat.copy()

    def close(self):
        if self._ok:
            try: openvr.shutdown()
            except: pass

@dataclass
class Bone:
    name:         str
    length:       float = 0.0
    local_offset: np.ndarray = field(default_factory=lambda: np.zeros(3))
    parent:       Optional["Bone"] = None
    children:     list = field(default_factory=list)
    world_pos:    np.ndarray = field(default_factory=lambda: np.zeros(3))
    world_quat:   np.ndarray = field(default_factory=lambda: np.array([1.,0.,0.,0.]))

    def attach(self, child: "Bone") -> "Bone":
        child.parent = self
        self.children.append(child)
        return child

    def set_rotation(self, q: np.ndarray):
        self.world_quat = quat_normalize(q)

    def tail_pos(self) -> np.ndarray:
        return self.world_pos + quat_rotate(self.world_quat, [0, -self.length, 0])

    def update(self):
        if self.parent is not None:
            offset_world = quat_rotate(self.parent.world_quat, self.local_offset)
            self.world_pos = self.parent.tail_pos() + offset_world
        for c in self.children:
            c.update()

class Skeleton:

    def __init__(self, body: dict):
        self.body          = dict(body)
        self.axis_corrections = {i: _DEFAULT_CORRECTION.copy() for i in range(1, 6)}
        self._lock         = threading.Lock()

        self._offsets      = {i: np.array([1., 0., 0., 0.]) for i in range(1, 6)}
        self._build_tree()

    def _build_tree(self):
        b = self.body
        half_w = b["hips_width"] / 2.0

        self._head      = Bone("HEAD")
        self._neck      = Bone("NECK",        length=b["neck"])
        self._uchest    = Bone("UPPER_CHEST", length=b["upper_chest"])
        self._chest     = Bone("CHEST",       length=b["chest"])
        self._waist     = Bone("WAIST",       length=b["waist"])
        self._hip       = Bone("HIP",         length=b["hip"])
        self._lhip      = Bone("LEFT_HIP",  local_offset=np.array([-half_w, 0., 0.]))
        self._rhip      = Bone("RIGHT_HIP", local_offset=np.array([ half_w, 0., 0.]))
        self._lul       = Bone("LEFT_UPPER_LEG",  length=b["upper_leg"])
        self._rul       = Bone("RIGHT_UPPER_LEG", length=b["upper_leg"])
        self._lll       = Bone("LEFT_LOWER_LEG",  length=b["lower_leg"])
        self._rll       = Bone("RIGHT_LOWER_LEG", length=b["lower_leg"])

        self._head.attach(self._neck).attach(self._uchest).attach(self._chest)
        self._chest.attach(self._waist).attach(self._hip)
        self._hip.attach(self._lhip).attach(self._lul).attach(self._lll)
        self._hip.attach(self._rhip).attach(self._rul).attach(self._rll)

        self._tracker_to_bone = {
            1: self._chest,
            2: self._lul,
            3: self._rul,
            4: self._lll,
            5: self._rll,
        }

    def rebuild(self):
        with self._lock:
            self._build_tree()

    def update_body(self, body: dict):
        self.body = dict(body)
        self.rebuild()

    def set_axis_correction(self, tracker_id: int, q: np.ndarray):
        if tracker_id not in self.axis_corrections:
            return
        with self._lock:
            self.axis_corrections[tracker_id] = quat_normalize(q)

    def set_all_axis_corrections(self, q: np.ndarray):
        with self._lock:
            for i in range(1, 6):
                self.axis_corrections[i] = quat_normalize(q)

    def get_axis_correction(self, tracker_id: int) -> np.ndarray:
        with self._lock:
            return self.axis_corrections[tracker_id].copy()

    def calibrate(self, raw_quats: dict):
        with self._lock:
            for tid, q in raw_quats.items():
                self._offsets[tid] = quat_inv(quat_normalize(q))
        print("[Skeleton] T-pose calibrated")

    def reset_calibration(self):
        with self._lock:
            for i in range(1, 6):
                self._offsets[i] = np.array([1., 0., 0., 0.])

    def _apply_corrections(self, raw_quat: np.ndarray, tid: int) -> np.ndarray:
        q_rel = quat_mul(self._offsets[tid], raw_quat)
        result = quat_mul(self.axis_corrections[tid], q_rel)
        return quat_normalize(result)

    def compute(self, raw_quats: dict, hmd_pos: np.ndarray, hmd_quat: np.ndarray,
                connected: dict) -> dict:
        with self._lock:
            offsets = dict(self._offsets)

        q = {tid: self._apply_corrections(raw_quats[tid], tid) for tid in raw_quats}

        self._head.world_pos  = hmd_pos.copy()
        self._head.world_quat = quat_normalize(hmd_quat)

        self._neck.set_rotation(hmd_quat)

        chest_q = q[1] if connected.get(1) else hmd_quat
        self._uchest.set_rotation(chest_q)
        self._chest.set_rotation(chest_q)
        self._waist.set_rotation(chest_q)
        self._hip.set_rotation(chest_q)
        self._lhip.set_rotation(chest_q)
        self._rhip.set_rotation(chest_q)

        hip_yaw = quat_yaw_only(chest_q)
        lul_q = q[2] if connected.get(2) else hip_yaw
        rul_q = q[3] if connected.get(3) else hip_yaw
        self._lul.set_rotation(lul_q)
        self._rul.set_rotation(rul_q)

        lll_q = q[4] if connected.get(4) else lul_q
        rll_q = q[5] if connected.get(5) else rul_q
        self._lll.set_rotation(lll_q)
        self._rll.set_rotation(rll_q)

        self._head.update()

        result = {}
        for tid, bone in self._tracker_to_bone.items():
            if tid in (2, 3, 4, 5):
                result[tid] = (bone.tail_pos().copy(), bone.world_quat.copy())
            else:
                result[tid] = (bone.world_pos.copy(), bone.world_quat.copy())
        return result

    def get_bones_snapshot(self) -> list:
        bones = [
            ("HEAD",            self._head),
            ("NECK",            self._neck),
            ("UPPER_CHEST",     self._uchest),
            ("CHEST",           self._chest),
            ("WAIST",           self._waist),
            ("HIP",             self._hip),
            ("LEFT_HIP",        self._lhip),
            ("RIGHT_HIP",       self._rhip),
            ("LEFT_UPPER_LEG",  self._lul),
            ("RIGHT_UPPER_LEG", self._rul),
            ("LEFT_LOWER_LEG",  self._lll),
            ("RIGHT_LOWER_LEG", self._rll),
        ]
        return [(name, b.world_pos.copy(), b.tail_pos().copy()) for name, b in bones]

    def get_tracker_positions(self) -> dict:
        out = {}
        for tid, bone in self._tracker_to_bone.items():
            if tid in (2, 3, 4, 5):
                out[tid] = bone.tail_pos().copy()
            else:
                out[tid] = bone.world_pos.copy()
        return out

class SkeletonLoop(threading.Thread):
    RATE_HZ = 90

    def __init__(self, skeleton: Skeleton, receiver: TrackerReceiver,
                 hmd: HMDReader, sender: DriverSender):
        super().__init__(daemon=True)
        self.skeleton = skeleton
        self.receiver = receiver
        self.hmd      = hmd
        self.sender   = sender
        self._running = True

    def run(self):
        period = 1.0 / self.RATE_HZ
        next_t = time.time()
        while self._running:
            try:
                hmd_pos, hmd_quat = self.hmd.get()
                raw = {i: self.receiver.get_quat(i) for i in range(1, 6)}
                conn = {i: self.receiver.is_connected(i) for i in range(1, 6)}
                poses = self.skeleton.compute(raw, hmd_pos, hmd_quat, conn)
                for tid, (pos, quat) in poses.items():
                    self.sender.send(tid, pos, quat)
            except Exception as e:
                print(f"[SkeletonLoop] {e}")

            next_t += period
            sleep = next_t - time.time()
            if sleep > 0:
                time.sleep(sleep)
            else:
                next_t = time.time()

    def stop(self):
        self._running = False

class Signals(QObject):
    rotation_received   = pyqtSignal(int, float, float, float, float)
    connection_changed  = pyqtSignal(int, bool, str)
    calibration_done    = pyqtSignal()

if OPENGL_OK:
    class OrientationGL(QGLWidget):

        def __init__(self):
            super().__init__()
            self._qw, self._qx, self._qy, self._qz = 1.0, 0.0, 0.0, 0.0
            self.setMinimumSize(280, 280)
            self._timer = QTimer(self)
            self._timer.timeout.connect(self.update)
            self._timer.start(33)

        def set_quat(self, qw, qx, qy, qz):
            self._qw, self._qx, self._qy, self._qz = qw, qx, qy, qz

        def initializeGL(self):
            glClearColor(0.05, 0.05, 0.10, 1.0)
            glEnable(GL_DEPTH_TEST)

        def resizeGL(self, w, h):
            glViewport(0, 0, w, max(1, h))
            glMatrixMode(GL_PROJECTION)
            glLoadIdentity()
            gluPerspective(45.0, w / max(1, h), 0.1, 50.0)
            glMatrixMode(GL_MODELVIEW)

        def paintGL(self):
            glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT)
            glLoadIdentity()
            gluLookAt(2.5, 2.0, 3.0,  0, 1.0, 0,  0, 1, 0)

            glLineWidth(1.0)
            glBegin(GL_LINES)
            glColor3f(0.20, 0.22, 0.30)
            n = 8
            step = 0.5
            for i in range(-n, n + 1):
                x = i * step
                glVertex3f(x, 0.0, -n * step)
                glVertex3f(x, 0.0,  n * step)
                glVertex3f(-n * step, 0.0, x)
                glVertex3f( n * step, 0.0, x)
            glEnd()

            glLineWidth(2.0)
            glBegin(GL_LINES)
            glColor3f(1, 0.3, 0.3); glVertex3f(0, 0, 0); glVertex3f(0.3, 0, 0)
            glColor3f(0.3, 1, 0.3); glVertex3f(0, 0, 0); glVertex3f(0, 0.3, 0)
            glColor3f(0.3, 0.3, 1); glVertex3f(0, 0, 0); glVertex3f(0, 0, 0.3)
            glEnd()

            glPushMatrix()
            glTranslatef(0.0, 1.0, 0.0)

            R = self._quat_to_matrix()
            from OpenGL.GL import glMultMatrixf
            mat = [
                R[0][0], R[1][0], R[2][0], 0,
                R[0][1], R[1][1], R[2][1], 0,
                R[0][2], R[1][2], R[2][2], 0,
                0,       0,       0,       1,
            ]
            glMultMatrixf(mat)

            glBegin(GL_QUADS)
            faces = [
                ([(0.7,-0.4,-0.4),(0.7, 0.4,-0.4),(0.7, 0.4, 0.4),(0.7,-0.4, 0.4)], (0.95, 0.30, 0.30)),
                ([(-0.7,-0.4,-0.4),(-0.7,-0.4, 0.4),(-0.7, 0.4, 0.4),(-0.7, 0.4,-0.4)], (0.55, 0.15, 0.15)),
                ([(-0.7, 0.4,-0.4),(-0.7, 0.4, 0.4),(0.7, 0.4, 0.4),(0.7, 0.4,-0.4)], (0.30, 0.90, 0.40)),
                ([(-0.7,-0.4,-0.4),(0.7,-0.4,-0.4),(0.7,-0.4, 0.4),(-0.7,-0.4, 0.4)], (0.15, 0.50, 0.20)),
                ([(-0.7,-0.4, 0.4),(0.7,-0.4, 0.4),(0.7, 0.4, 0.4),(-0.7, 0.4, 0.4)], (0.30, 0.55, 0.95)),
                ([(-0.7,-0.4,-0.4),(-0.7, 0.4,-0.4),(0.7, 0.4,-0.4),(0.7,-0.4,-0.4)], (0.15, 0.30, 0.55)),
            ]
            for verts, color in faces:
                glColor3f(*color)
                for v in verts:
                    glVertex3f(*v)
            glEnd()

            glColor3f(0.05, 0.05, 0.05)
            glLineWidth(1.5)
            edges = [
                ((-0.7,-0.4,-0.4),(0.7,-0.4,-0.4)), ((-0.7,0.4,-0.4),(0.7,0.4,-0.4)),
                ((-0.7,-0.4,0.4),(0.7,-0.4,0.4)),   ((-0.7,0.4,0.4),(0.7,0.4,0.4)),
                ((-0.7,-0.4,-0.4),(-0.7,0.4,-0.4)), ((0.7,-0.4,-0.4),(0.7,0.4,-0.4)),
                ((-0.7,-0.4,0.4),(-0.7,0.4,0.4)),   ((0.7,-0.4,0.4),(0.7,0.4,0.4)),
                ((-0.7,-0.4,-0.4),(-0.7,-0.4,0.4)), ((0.7,-0.4,-0.4),(0.7,-0.4,0.4)),
                ((-0.7,0.4,-0.4),(-0.7,0.4,0.4)),   ((0.7,0.4,-0.4),(0.7,0.4,0.4)),
            ]
            glBegin(GL_LINES)
            for a, b in edges:
                glVertex3f(*a); glVertex3f(*b)
            glEnd()

            glLineWidth(3.0)
            glBegin(GL_LINES)
            glColor3f(1.0, 0.2, 0.2); glVertex3f(0,0,0); glVertex3f(0.9, 0, 0)
            glColor3f(0.2, 1.0, 0.2); glVertex3f(0,0,0); glVertex3f(0, 0.6, 0)
            glColor3f(0.3, 0.5, 1.0); glVertex3f(0,0,0); glVertex3f(0, 0, 0.6)
            glEnd()

            glPopMatrix()

        def _quat_to_matrix(self):
            w, x, y, z = self._qw, self._qx, self._qy, self._qz
            n = math.sqrt(w*w + x*x + y*y + z*z)
            if n < 1e-9:
                return [[1,0,0],[0,1,0],[0,0,1]]
            w/=n; x/=n; y/=n; z/=n
            return [
                [1 - 2*(y*y+z*z),  2*(x*y - z*w),    2*(x*z + y*w)],
                [2*(x*y + z*w),    1 - 2*(x*x+z*z),  2*(y*z - x*w)],
                [2*(x*z - y*w),    2*(y*z + x*w),    1 - 2*(x*x+y*y)],
            ]

    class OrientationWindow(QWidget):

        def __init__(self, tracker_id: int, skeleton: "Skeleton" = None):
            super().__init__()
            self._tid      = tracker_id
            self._skeleton = skeleton
            role = TRACKER_ROLES[tracker_id]
            self.setWindowTitle(f"3D визуализация #{tracker_id} {role}")
            self.resize(420, 480)
            self.setStyleSheet("background:#ffffff;color:#111;")

            lay = QVBoxLayout(self)
            lay.setContentsMargins(8, 8, 8, 8)
            lay.setSpacing(6)

            self._gl_raw = OrientationGL()
            lay.addWidget(self._gl_raw, 1)

            self._raw_lbls = {}
            grid = QGridLayout()
            for i, name in enumerate(("qw", "qx", "qy", "qz")):
                lb = QLabel(f"{name}:"); lb.setStyleSheet("color:#666;")
                grid.addWidget(lb, i // 2, (i % 2) * 2)
                v = QLabel("0.000")
                v.setStyleSheet("font-family:monospace;color:#111;")
                grid.addWidget(v, i // 2, (i % 2) * 2 + 1)
                self._raw_lbls[name] = v
            lay.addLayout(grid)

        def update_quat(self, qw, qx, qy, qz):
            self._gl_raw.set_quat(qw, qx, qy, qz)
            self._raw_lbls["qw"].setText(f"{qw:+.3f}")
            self._raw_lbls["qx"].setText(f"{qx:+.3f}")
            self._raw_lbls["qy"].setText(f"{qy:+.3f}")
            self._raw_lbls["qz"].setText(f"{qz:+.3f}")

else:
    class OrientationWindow(QWidget):
        def __init__(self, tracker_id: int, skeleton=None):
            super().__init__()
            self.setWindowTitle("3D визуализация — недоступно")
            self.resize(300, 100)
            QLabel("PyOpenGL не установлен", self)

        def update_quat(self, *args):
            pass

class TrackerWidget(QGroupBox):

    def __init__(self, tracker_id: int, ui_scale: float = 1.0,
                 skeleton=None):
        role = TRACKER_ROLES[tracker_id]
        super().__init__(f"#{tracker_id}  {role}")
        self.tracker_id = tracker_id
        self.connected  = False
        self._scale     = ui_scale
        self._skeleton  = skeleton
        self._qw = 1.0; self._qx = 0.0; self._qy = 0.0; self._qz = 0.0
        self._view: Optional[OrientationWindow] = None

        lay = QVBoxLayout(self)
        lay.setSpacing(4)
        lay.setContentsMargins(8, 10, 8, 8)

        self._status = QLabel("Не подключён")
        self._status.setStyleSheet("color:#888;font-weight:bold;")
        lay.addWidget(self._status)

        grid = QGridLayout()
        grid.setSpacing(2)
        self._labels = {}
        for row, name in enumerate(("qw", "qx", "qy", "qz")):
            grid.addWidget(QLabel(f"{name}:"), row, 0)
            v = QLabel("0.000")
            v.setStyleSheet("font-family:monospace;")
            grid.addWidget(v, row, 1)
            self._labels[name] = v
        lay.addLayout(grid)

        self._ip = QLabel("IP: —")
        self._ip.setStyleSheet("color:#888;font-size:9px;")
        lay.addWidget(self._ip)

        self._btn = QPushButton("3D визуализация")
        self._btn.setEnabled(False)
        self._btn.setStyleSheet(
            "QPushButton{color:#111;border:1px solid #bbb;"
            "border-radius:3px;padding:3px;font-size:10px;}"
            "QPushButton:hover{background:#e0e0e0;}"
            "QPushButton:disabled{color:#bbb;border:1px solid #ddd;}"
        )
        self._btn.clicked.connect(self._open_3d)
        lay.addWidget(self._btn)

        self.setStyleSheet(
            "QGroupBox{border:1px solid #bbb;"
            "border-radius:6px;color:#111;margin-top:8px;}"
            "QGroupBox::title{subcontrol-origin:margin;subcontrol-position:top left;"
            "padding:0 6px;left:8px;color:#333;font-weight:bold;}"
        )
        self.setMinimumWidth(int(150 * ui_scale))
        self.setMaximumWidth(int(180 * ui_scale))

    def update_quat(self, qw, qx, qy, qz):
        if not self.connected:
            return
        self._qw, self._qx, self._qy, self._qz = qw, qx, qy, qz
        self._labels["qw"].setText(f"{qw:+.3f}")
        self._labels["qx"].setText(f"{qx:+.3f}")
        self._labels["qy"].setText(f"{qy:+.3f}")
        self._labels["qz"].setText(f"{qz:+.3f}")
        if self._view and self._view.isVisible():
            self._view.update_quat(qw, qx, qy, qz)

    def _open_3d(self):
        if self._view is None:
            self._view = OrientationWindow(self.tracker_id, self._skeleton)
        self._view.update_quat(self._qw, self._qx, self._qy, self._qz)
        self._view.show()
        self._view.raise_()
        self._view.activateWindow()

    def set_connection(self, connected: bool, ip: str):
        self.connected = connected
        if connected:
            self._status.setText("Подключен")
            self._status.setStyleSheet("color:#080;font-weight:bold;")
            self._btn.setEnabled(True)
            self._ip.setText(f"IP: {ip}")
        else:
            self._status.setText("Отключен")
            self._status.setStyleSheet("color:#aaa;font-weight:bold;")
            self._btn.setEnabled(False)
            self._ip.setText("IP: —")
            for v in self._labels.values():
                v.setText("0.000")

class BodyTab(QWidget):
    changed = pyqtSignal(dict)

    FIELDS = [
        ("neck",        "Шея (м)",            0.05, 0.20, 0.005),
        ("upper_chest", "Верх груди (м)",     0.05, 0.30, 0.005),
        ("chest",       "Грудь (м)",          0.05, 0.30, 0.005),
        ("waist",       "Поясница (м)",       0.05, 0.40, 0.005),
        ("hip",         "Таз вертикаль (м)",  0.01, 0.15, 0.005),
        ("hips_width",  "Ширина таза (м)",    0.10, 0.50, 0.005),
        ("upper_leg",   "Бедро (м)",          0.20, 0.70, 0.005),
        ("lower_leg",   "Голень (м)",         0.20, 0.70, 0.005),
        ("foot",        "Стопа (м)",          0.01, 0.15, 0.005),
    ]

    def __init__(self, body: dict):
        super().__init__()
        form = QFormLayout(self)
        form.setSpacing(5)
        self._spins = {}
        for key, label, mn, mx, step in self.FIELDS:
            sp = QDoubleSpinBox()
            sp.setRange(mn, mx); sp.setSingleStep(step)
            sp.setDecimals(3); sp.setValue(body[key])
            sp.valueChanged.connect(self._emit)
            self._spins[key] = sp
            form.addRow(label, sp)

    def _emit(self):
        self.changed.emit({k: s.value() for k, s in self._spins.items()})

class AxesTab(QWidget):
    correction_changed = pyqtSignal(int, np.ndarray)
    apply_to_all       = pyqtSignal(np.ndarray)

    def __init__(self):
        super().__init__()
        lay = QVBoxLayout(self)
        lay.setContentsMargins(14, 10, 14, 10)
        lay.setSpacing(8)

        grid_box = QGroupBox("")
        grid_box.setStyleSheet(
            "QGroupBox{color:#333;border:1px solid #bbb;"
            "border-radius:4px;margin-top:6px;}"
            "QGroupBox::title{subcontrol-origin:margin;padding:0 4px;color:#333;}"
        )
        grid = QGridLayout(grid_box)
        grid.setSpacing(6)

        h0 = QLabel("Трекер"); h0.setStyleSheet("font-weight:bold;color:#333;")
        h1 = QLabel(""); h1.setStyleSheet("font-weight:bold;color:#333;")
        grid.addWidget(h0, 0, 0)
        grid.addWidget(h1, 0, 1)

        self._combos = {}
        for row, tid in enumerate(range(1, 6), 1):
            role = TRACKER_ROLES[tid]
            lbl = QLabel(f"#{tid}  {role}")
            lbl.setStyleSheet("color:#111;")
            grid.addWidget(lbl, row, 0)

            combo = QComboBox()
            for name in AXES_PRESETS:
                combo.addItem(name)
            combo.setCurrentText("Без коррекции")
            combo.currentTextChanged.connect(
                lambda name, t=tid: self._on_change(t, name))
            grid.addWidget(combo, row, 1)
            self._combos[tid] = combo

        lay.addWidget(grid_box)

        all_row = QHBoxLayout()
        all_row.addWidget(QLabel("Применить ко всем:"))
        self._all_combo = QComboBox()
        for name in AXES_PRESETS:
            self._all_combo.addItem(name)
        self._all_combo.setCurrentText("Без коррекции")
        all_row.addWidget(self._all_combo, 1)

        all_btn = QPushButton("Применить")
        all_btn.setStyleSheet(
            "QPushButton{color:#111;border:1px solid #aaa;"
            "border-radius:4px;padding:4px 12px;}"
            "QPushButton:hover{background:#d8d8d8;}"
        )
        all_btn.clicked.connect(self._on_apply_all)
        all_row.addWidget(all_btn)
        lay.addLayout(all_row)

        lay.addStretch()

    def _on_change(self, tid: int, name: str):
        q = AXES_PRESETS.get(name)
        if q is not None:
            self.correction_changed.emit(tid, q.copy())

    def _on_apply_all(self):
        name = self._all_combo.currentText()
        q = AXES_PRESETS.get(name)
        if q is None:
            return
        for combo in self._combos.values():
            combo.blockSignals(True)
            combo.setCurrentText(name)
            combo.blockSignals(False)
        self.apply_to_all.emit(q.copy())

class VRBTApp(QMainWindow):

    def __init__(self, ui_scale: float = 1.0):
        super().__init__()
        self._scale = ui_scale
        self.setWindowTitle("VRBT")
        self.setGeometry(80, 80, int(900 * ui_scale), int(720 * ui_scale))
        self.setStyleSheet("background:#ffffff;color:#111;")

        self._body = dict(DEFAULT_BODY)

        self._signals  = Signals()
        self._signals.rotation_received.connect(self._on_rotation)
        self._signals.connection_changed.connect(self._on_connection)
        self._signals.calibration_done.connect(self._on_cal_done)

        self._receiver = TrackerReceiver(TRACKER_UDP_PORT, self._signals)
        self._sender   = DriverSender(DRIVER_UDP_HOST, DRIVER_UDP_PORT)
        self._hmd      = HMDReader()
        self._skeleton = Skeleton(self._body)
        self._loop     = SkeletonLoop(self._skeleton, self._receiver,
                                       self._hmd, self._sender)

        self._cal_timer     = QTimer(self)
        self._cal_timer.timeout.connect(self._cal_tick)
        self._cal_countdown = 0

        self._build_ui()

        self._receiver.start()
        self._loop.start()

        self._hmd_timer = QTimer(self)
        self._hmd_timer.timeout.connect(self._update_hmd_label)
        self._hmd_timer.start(200)

    def _build_ui(self):
        root = QWidget()
        self.setCentralWidget(root)
        v = QVBoxLayout(root)
        v.setSpacing(6)
        v.setContentsMargins(10, 8, 10, 8)

        bar = QHBoxLayout()
        ok = QLabel("● Сервер запущен")
        ok.setStyleSheet("color:#080;font-weight:bold;")
        bar.addWidget(ok)

        self._conn_lbl = QLabel("Подключено: 0/5")
        bar.addWidget(self._conn_lbl)

        bar.addWidget(QLabel(f"UDP :{TRACKER_UDP_PORT}"))

        self._hmd_lbl = QLabel("HMD: —")
        self._hmd_lbl.setStyleSheet("font-size:10px;")
        bar.addWidget(self._hmd_lbl)

        bar.addStretch()

        self._cal_btn = QPushButton("Калибровка T-позы")
        self._cal_btn.setFixedWidth(int(180 * self._scale))

        self._cal_btn.clicked.connect(self._start_calibration)
        bar.addWidget(self._cal_btn)

        self._cal_lbl = QLabel("")
        self._cal_lbl.setFixedWidth(int(140 * self._scale))
        self._cal_lbl.setStyleSheet("color:#c60;font-weight:bold;")
        bar.addWidget(self._cal_lbl)

        v.addLayout(bar)

        sep = QFrame()
        sep.setFrameShape(QFrame.HLine)
        sep.setStyleSheet("color:#ccc;")
        v.addWidget(sep)

        trow = QHBoxLayout()
        trow.setSpacing(8)
        self._widgets = {}
        for tid in range(1, 6):
            w = TrackerWidget(tid, self._scale, skeleton=self._skeleton)
            self._widgets[tid] = w
            trow.addWidget(w)
        trow.addStretch()
        v.addLayout(trow)

        tabs = QTabWidget()

        if OPENGL_OK:
            view_tab = SkeletonViewTab(self._skeleton, self._hmd)
            tabs.addTab(view_tab, "Скелет")

        body_tab = BodyTab(self._body)
        body_tab.changed.connect(self._on_body_changed)
        tabs.addTab(body_tab, "Пропорции тела")

        axes_tab = AxesTab()
        axes_tab.correction_changed.connect(self._skeleton.set_axis_correction)
        axes_tab.apply_to_all.connect(self._skeleton.set_all_axis_corrections)
        tabs.addTab(axes_tab, "Оси")

        v.addWidget(tabs, 1)

    def _on_rotation(self, tid, qw, qx, qy, qz):
        if tid in self._widgets:
            self._widgets[tid].update_quat(qw, qx, qy, qz)

    def _on_connection(self, tid: int, connected: bool, ip: str):
        if tid in self._widgets:
            self._widgets[tid].set_connection(connected, ip)
        n = sum(1 for w in self._widgets.values() if w.connected)
        self._conn_lbl.setText(f"Подключено: {n}/5")

    def _on_body_changed(self, body: dict):
        self._body.update(body)
        self._skeleton.update_body(self._body)

    def _update_hmd_label(self):
        pos, _ = self._hmd.get()
        self._hmd_lbl.setText(f"HMD: x={pos[0]:.2f} y={pos[1]:.2f} z={pos[2]:.2f}")

    def _start_calibration(self):
        if self._cal_timer.isActive():
            return
        self._cal_countdown = 2
        self._cal_btn.setEnabled(False)
        self._cal_lbl.setText(f"T-поза: {self._cal_countdown}")
        self._cal_timer.start(1000)

    def _cal_tick(self):
        self._cal_countdown -= 1
        if self._cal_countdown > 0:
            self._cal_lbl.setText(f"T-поза: {self._cal_countdown}")
        else:
            self._cal_timer.stop()
            raw = {i: self._receiver.get_quat(i) for i in range(1, 6)}
            self._skeleton.calibrate(raw)
            self._signals.calibration_done.emit()

    def _on_cal_done(self):
        self._cal_lbl.setStyleSheet("color:#080;font-weight:bold;")
        self._cal_lbl.setText("✓ Готово")
        self._cal_btn.setEnabled(True)
        QTimer.singleShot(2500, lambda: (
            self._cal_lbl.setText(""),
            self._cal_lbl.setStyleSheet("color:#c60;font-weight:bold;")
        ))

    def closeEvent(self, event):
        self._loop.stop()
        self._receiver.stop()
        self._sender.close()
        self._hmd.close()
        event.accept()

if OPENGL_OK:
    BONE_COLORS = {
        "HEAD":             (0.95, 0.85, 0.65),
        "NECK":             (0.80, 0.80, 0.80),
        "UPPER_CHEST":      (0.55, 0.75, 1.00),
        "CHEST":            (0.40, 0.65, 1.00),
        "WAIST":            (0.65, 0.65, 0.85),
        "HIP":              (0.55, 0.55, 0.75),
        "LEFT_HIP":         (0.40, 0.40, 0.55),
        "RIGHT_HIP":        (0.40, 0.40, 0.55),
        "LEFT_UPPER_LEG":   (0.40, 0.85, 0.50),
        "RIGHT_UPPER_LEG":  (0.85, 0.40, 0.85),
        "LEFT_LOWER_LEG":   (0.95, 0.65, 0.30),
        "RIGHT_LOWER_LEG":  (0.85, 0.85, 0.30),
    }
    TRACKER_COLORS = {
        1: (0.40, 0.65, 1.00),
        2: (0.40, 0.85, 0.50),
        3: (0.85, 0.40, 0.85),
        4: (0.95, 0.65, 0.30),
        5: (0.85, 0.85, 0.30),
    }

    class SkeletonView(QGLWidget):

        def __init__(self, skeleton: "Skeleton", hmd: "HMDReader"):
            super().__init__()
            self.skeleton = skeleton
            self.hmd      = hmd
            self.setMinimumSize(400, 400)
            self.setFocusPolicy(Qt.StrongFocus)

            self._cam_yaw   = 30.0
            self._cam_pitch = -10.0
            self._cam_dist  = 3.5
            self._cam_target = np.array([0.0, 1.0, 0.0])

            self._last_mouse = None

            self._timer = QTimer(self)
            self._timer.timeout.connect(self.update)
            self._timer.start(33)

        def mousePressEvent(self, e):
            self._last_mouse = e.pos()

        def mouseMoveEvent(self, e):
            if self._last_mouse is None:
                return
            dx = e.x() - self._last_mouse.x()
            dy = e.y() - self._last_mouse.y()
            self._cam_yaw   += dx * 0.4
            self._cam_pitch += dy * 0.4
            self._cam_pitch = max(-89, min(89, self._cam_pitch))
            self._last_mouse = e.pos()

        def mouseReleaseEvent(self, e):
            self._last_mouse = None

        def wheelEvent(self, e):
            delta = e.angleDelta().y() / 120.0
            self._cam_dist *= 0.9 ** delta
            self._cam_dist = max(0.5, min(15.0, self._cam_dist))

        def initializeGL(self):
            glClearColor(0.05, 0.05, 0.10, 1.0)
            glEnable(GL_DEPTH_TEST)

        def resizeGL(self, w, h):
            glViewport(0, 0, w, max(1, h))
            glMatrixMode(GL_PROJECTION)
            glLoadIdentity()
            gluPerspective(50.0, w / max(1, h), 0.05, 50.0)
            glMatrixMode(GL_MODELVIEW)

        def paintGL(self):
            glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT)
            glLoadIdentity()

            yaw_r   = math.radians(self._cam_yaw)
            pitch_r = math.radians(self._cam_pitch)
            cx = self._cam_target[0] + self._cam_dist * math.cos(pitch_r) * math.sin(yaw_r)
            cy = self._cam_target[1] + self._cam_dist * math.sin(pitch_r)
            cz = self._cam_target[2] + self._cam_dist * math.cos(pitch_r) * math.cos(yaw_r)

            gluLookAt(cx, cy, cz,
                      self._cam_target[0], self._cam_target[1], self._cam_target[2],
                      0.0, 1.0, 0.0)

            self._draw_floor()
            self._draw_axes()
            self._draw_skeleton()

        def _draw_floor(self):
            glLineWidth(1.0)
            glBegin(GL_LINES)
            glColor3f(0.20, 0.22, 0.30)
            n = 8
            step = 0.5
            for i in range(-n, n + 1):
                x = i * step
                glVertex3f(x, 0.0, -n * step)
                glVertex3f(x, 0.0,  n * step)
                glVertex3f(-n * step, 0.0, x)
                glVertex3f( n * step, 0.0, x)
            glEnd()

        def _draw_axes(self):
            glLineWidth(2.0)
            glBegin(GL_LINES)
            glColor3f(1, 0.3, 0.3); glVertex3f(0, 0, 0); glVertex3f(0.3, 0, 0)
            glColor3f(0.3, 1, 0.3); glVertex3f(0, 0, 0); glVertex3f(0, 0.3, 0)
            glColor3f(0.3, 0.3, 1); glVertex3f(0, 0, 0); glVertex3f(0, 0, 0.3)
            glEnd()

        def _draw_skeleton(self):
            try:
                bones = self.skeleton.get_bones_snapshot()
                trackers = self.skeleton.get_tracker_positions()
                hmd_pos, _ = self.hmd.get()
            except Exception:
                return

            if bones:
                center = np.mean([h for _, h, _ in bones], axis=0)
                self._cam_target = self._cam_target * 0.9 + center * 0.1

            glLineWidth(4.0)
            glBegin(GL_LINES)
            for name, head, tail in bones:
                col = BONE_COLORS.get(name, (0.7, 0.7, 0.7))
                glColor3f(*col)
                glVertex3f(*head)
                glVertex3f(*tail)
            glEnd()

            glPointSize(8.0)
            glBegin(GL_POINTS)
            glColor3f(0.95, 0.95, 0.95)
            for _, head, _ in bones:
                glVertex3f(*head)
            for _, _, tail in bones[-2:]:
                glVertex3f(*tail)
            glEnd()

            glPointSize(14.0)
            glBegin(GL_POINTS)
            glColor3f(1.0, 0.9, 0.3)
            glVertex3f(*hmd_pos)
            glEnd()

            quad = gluNewQuadric()
            for tid, pos in trackers.items():
                col = TRACKER_COLORS.get(tid, (1, 1, 1))
                glPushMatrix()
                glTranslatef(pos[0], pos[1], pos[2])
                glColor3f(*col)
                gluSphere(quad, 0.04, 12, 12)
                glPopMatrix()

    class SkeletonViewTab(QWidget):

        def __init__(self, skeleton: "Skeleton", hmd: "HMDReader"):
            super().__init__()
            lay = QHBoxLayout(self)
            lay.setContentsMargins(8, 8, 8, 8)
            lay.setSpacing(10)

            self._view = SkeletonView(skeleton, hmd)
            lay.addWidget(self._view, 1)

            side = QVBoxLayout()
            side.setSpacing(6)

            legend_frame = QFrame()
            legend_frame.setObjectName("LegendFrame")
            legend_frame.setStyleSheet(
                "#LegendFrame{border:1px solid #bbb;border-radius:4px;}"
                "#LegendFrame QLabel{border:none;background:transparent;}"
            )
            lg = QGridLayout(legend_frame)
            lg.setHorizontalSpacing(2)
            lg.setVerticalSpacing(2)
            lg.setContentsMargins(8, 6, 8, 6)

            entries = list(TRACKER_ROLES_FOR_GUI.items()) + [(0, "HMD")]
            for row, (tid, role) in enumerate(entries):
                if tid == 0:
                    col = (1.0, 0.9, 0.3)
                    label_text = role
                else:
                    col = TRACKER_COLORS.get(tid, (1, 1, 1))
                    label_text = f"#{tid} {role}"
                hex_col = "#{:02x}{:02x}{:02x}".format(
                    int(col[0]*255), int(col[1]*255), int(col[2]*255))
                dot = QLabel("●")
                dot.setStyleSheet(
                    f"color:{hex_col};font-size:18px;font-weight:bold;"
                    "padding:0;margin:0;"
                )
                dot.setFixedWidth(16)
                lg.addWidget(dot, row, 0)
                lbl = QLabel(label_text)
                lbl.setStyleSheet("color:#111;font-size:10px;padding:0;margin:0;")
                lg.addWidget(lbl, row, 1)
            side.addWidget(legend_frame)

            side.addStretch()
            sw = QWidget()
            sw.setLayout(side)
            sw.setFixedWidth(180)
            lay.addWidget(sw)

class ScaleDialog(QDialog):
    STEPS = [75, 100, 125, 150, 175, 200]

    def __init__(self):
        super().__init__()
        self.setWindowTitle("Масштаб интерфейса")
        self.setFixedSize(330, 150)
        self.setStyleSheet("background:#ffffff;color:#111;")
        v = QVBoxLayout(self)
        v.addWidget(QLabel("Выбери масштаб под свой экран:"))

        row = QHBoxLayout()
        self._lbl = QLabel("100%")
        self._lbl.setStyleSheet("font-size:14px;font-weight:bold;color:#7af;min-width:50px;")
        self._lbl.setAlignment(Qt.AlignCenter)

        self._slider = QSlider(Qt.Horizontal)
        self._slider.setRange(0, len(self.STEPS) - 1)
        self._slider.setValue(1)
        self._slider.setTickPosition(QSlider.TicksBelow)
        self._slider.valueChanged.connect(
            lambda i: self._lbl.setText(f"{self.STEPS[i]}%"))

        row.addWidget(self._slider, 1)
        row.addWidget(self._lbl)
        v.addLayout(row)

        bb = QDialogButtonBox(QDialogButtonBox.Ok)
        bb.accepted.connect(self.accept)
        v.addWidget(bb)

    def scale(self) -> float:
        return self.STEPS[self._slider.value()] / 100.0

def main():
    QApplication.setAttribute(Qt.AA_EnableHighDpiScaling, True)
    QApplication.setAttribute(Qt.AA_UseHighDpiPixmaps, True)

    app = QApplication(sys.argv)
    app.setStyle("Fusion")

    from PyQt5.QtGui import QPalette, QColor
    pal = QPalette()
    pal.setColor(QPalette.Window,        QColor(255, 255, 255))
    pal.setColor(QPalette.WindowText,    QColor(20, 20, 20))
    pal.setColor(QPalette.Base,          QColor(255, 255, 255))
    pal.setColor(QPalette.AlternateBase, QColor(245, 245, 245))
    pal.setColor(QPalette.Text,          QColor(20, 20, 20))
    pal.setColor(QPalette.Button,        QColor(240, 240, 240))
    pal.setColor(QPalette.ButtonText,    QColor(20, 20, 20))
    pal.setColor(QPalette.Highlight,     QColor(70, 130, 200))
    pal.setColor(QPalette.HighlightedText, QColor(255, 255, 255))
    pal.setColor(QPalette.ToolTipBase,   QColor(255, 255, 220))
    pal.setColor(QPalette.ToolTipText,   QColor(20, 20, 20))
    app.setPalette(pal)

    win = VRBTApp(ui_scale=1.0)
    win.show()
    sys.exit(app.exec_())

if __name__ == "__main__":
    main()
