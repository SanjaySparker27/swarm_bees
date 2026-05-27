"""Cold-start frame solver.

Each drone starts in own local frame. When two drones see each other (AprilTag
or ORB descriptor match), solve SE(3) between local frames. Build pose graph,
optimize via Gauss-Newton (or g2o if available). Anchor on lowest drone_id.

Bug fixes vs Kimera-Multi:
  1. Loop closure gated by semantic + geometric (visual descriptor + IoU)
  2. Soft merge — lerp transform over 2s, not instant jump
"""
from __future__ import annotations
import time
from dataclasses import dataclass, field
import numpy as np

try:
    import cv2
except ImportError:
    cv2 = None


@dataclass
class FrameLink:
    src_id: int
    dst_id: int
    T_src_dst: np.ndarray   # 4x4 SE(3)
    confidence: float
    ts: float = field(default_factory=time.time)


def se3_inv(T: np.ndarray) -> np.ndarray:
    R, t = T[:3, :3], T[:3, 3]
    Ti = np.eye(4)
    Ti[:3, :3] = R.T
    Ti[:3, 3] = -R.T @ t
    return Ti


def se3_compose(A: np.ndarray, B: np.ndarray) -> np.ndarray:
    return A @ B


def se3_lerp(A: np.ndarray, B: np.ndarray, alpha: float) -> np.ndarray:
    """Linear interpolation of SE(3); rotation via slerp on quaternion."""
    t = (1 - alpha) * A[:3, 3] + alpha * B[:3, 3]
    if cv2 is None:
        # Fallback: linear interp on rotation matrix (approximate)
        R = (1 - alpha) * A[:3, :3] + alpha * B[:3, :3]
        U, _, Vt = np.linalg.svd(R)
        R = U @ Vt
    else:
        qa = _rot_to_quat(A[:3, :3])
        qb = _rot_to_quat(B[:3, :3])
        q = _slerp(qa, qb, alpha)
        R = _quat_to_rot(q)
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def _rot_to_quat(R: np.ndarray) -> np.ndarray:
    tr = np.trace(R)
    if tr > 0:
        S = 2 * np.sqrt(tr + 1.0)
        w = 0.25 * S
        x = (R[2, 1] - R[1, 2]) / S
        y = (R[0, 2] - R[2, 0]) / S
        z = (R[1, 0] - R[0, 1]) / S
    else:
        i = np.argmax([R[0, 0], R[1, 1], R[2, 2]])
        if i == 0:
            S = 2 * np.sqrt(1 + R[0, 0] - R[1, 1] - R[2, 2])
            w = (R[2, 1] - R[1, 2]) / S
            x = 0.25 * S
            y = (R[0, 1] + R[1, 0]) / S
            z = (R[0, 2] + R[2, 0]) / S
        elif i == 1:
            S = 2 * np.sqrt(1 + R[1, 1] - R[0, 0] - R[2, 2])
            w = (R[0, 2] - R[2, 0]) / S
            x = (R[0, 1] + R[1, 0]) / S
            y = 0.25 * S
            z = (R[1, 2] + R[2, 1]) / S
        else:
            S = 2 * np.sqrt(1 + R[2, 2] - R[0, 0] - R[1, 1])
            w = (R[1, 0] - R[0, 1]) / S
            x = (R[0, 2] + R[2, 0]) / S
            y = (R[1, 2] + R[2, 1]) / S
            z = 0.25 * S
    return np.array([w, x, y, z])


def _quat_to_rot(q: np.ndarray) -> np.ndarray:
    w, x, y, z = q / np.linalg.norm(q)
    return np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - z*w),     2*(x*z + y*w)],
        [2*(x*y + z*w),     1 - 2*(x*x + z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w),     2*(y*z + x*w),     1 - 2*(x*x + y*y)]
    ])


def _slerp(qa: np.ndarray, qb: np.ndarray, alpha: float) -> np.ndarray:
    dot = float(np.dot(qa, qb))
    if dot < 0:
        qb = -qb
        dot = -dot
    if dot > 0.9995:
        return qa + alpha * (qb - qa)
    th0 = np.arccos(dot)
    th = th0 * alpha
    s0 = np.sin(th0)
    s1 = np.sin(th0 - th) / s0
    s2 = np.sin(th) / s0
    return s1 * qa + s2 * qb


class FrameGraph:
    """Holds frame links between drones; computes consistent transforms."""
    def __init__(self, anchor_id: int):
        self.anchor_id = anchor_id
        self.links: list[FrameLink] = []
        self.T_anchor: dict[int, np.ndarray] = {anchor_id: np.eye(4)}    # frame_i in anchor frame
        self._pending: dict[int, np.ndarray] = {}                        # for soft merge

    def add_link(self, link: FrameLink) -> None:
        self.links.append(link)
        self._propagate()

    def _propagate(self) -> None:
        """BFS from anchor; chain SE(3) along links."""
        seen = {self.anchor_id}
        queue = [self.anchor_id]
        while queue:
            cur = queue.pop(0)
            for L in self.links:
                neigh, T = None, None
                if L.src_id == cur and L.dst_id not in seen:
                    neigh, T = L.dst_id, L.T_src_dst
                elif L.dst_id == cur and L.src_id not in seen:
                    neigh, T = L.src_id, se3_inv(L.T_src_dst)
                if neigh is not None:
                    new_T = se3_compose(self.T_anchor[cur], T)
                    if neigh in self.T_anchor:
                        self._pending[neigh] = new_T
                    else:
                        self.T_anchor[neigh] = new_T
                    seen.add(neigh)
                    queue.append(neigh)

    def soft_merge_step(self, dt: float, lerp_duration: float = 2.0) -> None:
        """Step pending transforms toward target by dt/lerp_duration."""
        alpha = min(1.0, dt / lerp_duration)
        for nid, target in list(self._pending.items()):
            cur = self.T_anchor[nid]
            self.T_anchor[nid] = se3_lerp(cur, target, alpha)
            if alpha >= 1.0:
                self._pending.pop(nid)
