import numpy as np


class KalmanFilter:
    """
    Two-state Kalman filter for vertical hand position.

    State:
        x[0] = normalized palm position
        x[1] = normalized palm velocity
    """

    def __init__(
        self,
        process_noise=0.1,
        measurement_noise=0.0001
    ):
        self.q = process_noise
        self.r = measurement_noise

        self.H = np.array([[1.0, 0.0]])
        self.R = np.array([[self.r]])
        self.I = np.eye(2)

        self.reset()

    def reset(self):
        """Reset the filter to its initial state."""

        self.x = np.zeros((2, 1))
        self.P = np.eye(2)
        self.initialized = False

    def update(self, measurement, dt):
        """Process a measurement and return filtered position."""

        if not np.isfinite(measurement):
            raise ValueError("Invalid measurement")

        if not np.isfinite(dt) or dt <= 0:
            raise ValueError("Invalid time interval")

        if not self.initialized:
            self.x[0, 0] = measurement
            self.x[1, 0] = 0.0
            self.initialized = True

            return float(self.x[0, 0])

        # State transition matrix
        F = np.array([
            [1.0, dt],
            [0.0, 1.0]
        ])

        # Process noise covariance
        Q = self.q * np.array([
            [dt**3 / 3, dt**2 / 2],
            [dt**2 / 2, dt]
        ])

        # Prediction
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q

        # Measurement innovation
        z = np.array([[measurement]])
        innovation = z - self.H @ self.x

        # Innovation covariance
        S = self.H @ self.P @ self.H.T + self.R

        # Kalman gain
        K = self.P @ self.H.T / S[0, 0]

        # State correction
        self.x = self.x + K @ innovation

        # Covariance correction (Joseph form)
        A = self.I - K @ self.H

        self.P = (
            A @ self.P @ A.T
            + K @ self.R @ K.T
        )

        return float(self.x[0, 0])

    @property
    def position(self):
        return float(self.x[0, 0])

    @property
    def velocity(self):
        return float(self.x[1, 0])
