"""
kalman_tracker.py — 4-state constant-velocity Kalman filter for target prediction.

State vector  : [cx, cy, vx, vy]  (pixel position + velocity)
Measurement   : [cx, cy]          (YOLO bounding-box centre)

Used by TrackingController to smooth detections and bridge short occlusions
without resetting the PID state.
"""

import numpy as np


class KalmanTracker:
    """
    Wraps a 2-D constant-velocity Kalman filter operating in pixel space.

    Typical usage inside the 'searching' state:

        if cx >= 0:                          # YOLO hit
            kalman.predict(dt)
            kalman.update(cx, cy)
            cx, cy = int(kalman.state[0]), int(kalman.state[1])
        elif kalman.initialized and kalman.frames_without_detection < kalman.max_predict_frames:
            cx, cy = kalman.predict(dt)      # predict-only (occlusion bridging)
            kalman.frames_without_detection += 1
        else:
            kalman.reset()                   # truly lost
    """

    def __init__(self):
        # ── State ─────────────────────────────────────────────────────────────
        self.state = np.zeros(4, dtype=float)   # [cx, cy, vx, vy]

        # ── Covariance / noise matrices ───────────────────────────────────────
        # P : initial estimate uncertainty
        self.P = np.diag([100.0, 100.0, 50.0, 50.0])
        # Q : process noise — how much the motion model drifts per step
        #     Position components (5) stay low; velocity components (10) are
        #     larger to allow the filter to adapt to direction changes.
        self.Q = np.diag([5.0, 5.0, 10.0, 10.0])
        # R : measurement noise — YOLO box centres jitter ~10-20 px
        self.R = np.diag([15.0, 15.0])

        # ── Fixed observation matrix: picks [cx, cy] from state ───────────────
        self.H = np.array([[1, 0, 0, 0],
                           [0, 1, 0, 0]], dtype=float)

        # ── Occlusion-bridging state ───────────────────────────────────────────
        self.initialized = False
        self.frames_without_detection = 0
        # ~0.75 s at 40 FPS; increase if occlusions are frequent and long
        self.max_predict_frames = 30

    # ── Internal helpers ───────────────────────────────────────────────────────

    def _get_F(self, dt: float) -> np.ndarray:
        """State-transition matrix for constant-velocity model given dt (seconds)."""
        return np.array([[1, 0, dt, 0],
                         [0, 1, 0, dt],
                         [0, 0, 1,  0],
                         [0, 0, 0,  1]], dtype=float)

    # ── Public API ─────────────────────────────────────────────────────────────

    def predict(self, dt: float):
        """
        Predict step — advance the state estimate by dt seconds.

        Should be called every frame before update() when a detection is
        available, or alone when YOLO misses (occlusion bridging).

        Returns (cx, cy) as integers for direct use in the PID.
        """
        F = self._get_F(dt)
        self.state = F @ self.state
        self.P = F @ self.P @ F.T + self.Q
        return int(self.state[0]), int(self.state[1])

    def update(self, cx: int, cy: int):
        """
        Correction step — incorporate a YOLO measurement [cx, cy].

        On the very first call the filter is initialised at the detected
        position with zero velocity; no prediction is applied because we
        have no prior state to correct.
        """
        if not self.initialized:
            # Bootstrap: set position from YOLO, assume zero velocity
            self.state = np.array([cx, cy, 0.0, 0.0], dtype=float)
            self.initialized = True
            self.frames_without_detection = 0
            return

        # Standard Kalman correction
        z = np.array([cx, cy], dtype=float)
        y = z - self.H @ self.state                        # innovation
        S = self.H @ self.P @ self.H.T + self.R           # innovation covariance
        K = self.P @ self.H.T @ np.linalg.inv(S)          # Kalman gain
        self.state = self.state + K @ y
        self.P = (np.eye(4) - K @ self.H) @ self.P
        self.frames_without_detection = 0

    def reset(self):
        """
        Full reset — call when the target is truly lost (occlusion budget
        exhausted) or on state transitions to standby / tilt_homing.
        """
        self.initialized = False
        self.state = np.zeros(4, dtype=float)
        self.P = np.diag([100.0, 100.0, 50.0, 50.0])
        self.frames_without_detection = 0
