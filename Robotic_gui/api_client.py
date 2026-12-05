"""HTTP client for the ESP32 robotic arm firmware API.

All endpoints use HTTP GET. Responses may be JSON (/state, /uptime) or
plain text (/stop, /estop, motion commands and error messages).
"""

from __future__ import annotations

import json
from dataclasses import dataclass
from typing import Any, Optional

import requests

DEFAULT_TIMEOUT = 2.0  # seconds


@dataclass
class ApiResult:
    """Outcome of a single API call."""

    ok: bool                      # True only for HTTP 200
    status_code: Optional[int]    # None if the request never reached the robot
    text: str                     # raw response body (or "" on transport error)
    json: Optional[Any] = None    # parsed body when it is valid JSON
    error: Optional[str] = None   # transport / validation error description
    url: str = ""                 # full request URL (for logging)

    @property
    def message(self) -> str:
        """Human-readable one-line summary for the GUI log."""
        if self.error is not None:
            return self.error
        body = self.text.strip()
        if self.ok:
            return body or "OK"
        if self.status_code == 403:
            return f"SAFETY LOCK: {body or 'Motion not allowed (safety state)'}"
        return f"HTTP {self.status_code}: {body or 'no body'}"


class ValidationError(ValueError):
    """Raised for invalid parameters before any request is sent."""


def normalize_base_url(base_url: str) -> str:
    url = base_url.strip().rstrip("/")
    if not url:
        raise ValidationError("Base URL is empty")
    if not url.lower().startswith(("http://", "https://")):
        url = "http://" + url
    return url


class ArmClient:
    """Thin, thread-safe client for the arm firmware.

    Each call performs a standalone requests.get so instances can be shared
    across worker threads without locking.
    """

    def __init__(self, base_url: str = "http://esp-arm.local",
                 timeout: float = DEFAULT_TIMEOUT):
        self.base_url = normalize_base_url(base_url)
        self.timeout = timeout

    # ------------------------------------------------------------------ core

    def _get(self, path: str, params: Optional[dict] = None) -> ApiResult:
        url = f"{self.base_url}{path}"
        try:
            resp = requests.get(url, params=params, timeout=self.timeout)
        except requests.exceptions.Timeout:
            return ApiResult(False, None, "", error=f"Timeout after {self.timeout}s",
                             url=url)
        except requests.exceptions.ConnectionError as exc:
            return ApiResult(False, None, "", error=f"Connection failed: {exc}",
                             url=url)
        except requests.exceptions.RequestException as exc:
            return ApiResult(False, None, "", error=f"Request error: {exc}", url=url)

        parsed = None
        try:
            parsed = json.loads(resp.text)
        except (ValueError, TypeError):
            pass  # plain-text response is normal for several endpoints

        return ApiResult(ok=(resp.status_code == 200),
                         status_code=resp.status_code,
                         text=resp.text,
                         json=parsed,
                         url=resp.url)

    # ----------------------------------------------------------- validation

    @staticmethod
    def _check_joint(value: int, name: str) -> int:
        value = int(value)
        if not 0 <= value <= 3:
            raise ValidationError(f"{name} must be 0..3 (got {value})")
        return value

    @staticmethod
    def _check_dir(direction: str) -> str:
        direction = str(direction).strip().upper()
        if direction not in ("R", "L"):
            raise ValidationError(f"dir must be R or L (got {direction!r})")
        return direction

    @staticmethod
    def _check_positive(value: float, name: str) -> float:
        value = float(value)
        if value <= 0:
            raise ValidationError(f"{name} must be > 0 (got {value})")
        return value

    # ------------------------------------------------------------ endpoints

    def rotate(self, joint: int, direction: str, deg: float, rpm: float) -> ApiResult:
        return self._get("/rotate", {
            "joint": self._check_joint(joint, "joint"),
            "dir": self._check_dir(direction),
            "deg": self._check_positive(deg, "deg"),
            "rpm": self._check_positive(rpm, "rpm"),
        })

    def cmd(self, axis: int, steps: int, rpm: float) -> ApiResult:
        # steps is an absolute target and may be negative or zero.
        return self._get("/cmd", {
            "axis": self._check_joint(axis, "axis"),
            "steps": int(steps),
            "rpm": self._check_positive(rpm, "rpm"),
        })

    def home(self, joint: int) -> ApiResult:
        """Logical home: firmware sets the joint's position counter to 0."""
        return self._get("/home", {"joint": self._check_joint(joint, "joint")})

    def setpos(self, joint: int, deg: Optional[float] = None,
               steps: Optional[int] = None) -> ApiResult:
        """Align software position with the real pose (exactly one of deg/steps)."""
        if (deg is None) == (steps is None):
            raise ValidationError("setpos needs exactly one of deg or steps")
        params: dict = {"joint": self._check_joint(joint, "joint")}
        if deg is not None:
            params["deg"] = float(deg)
        else:
            params["steps"] = int(steps)
        return self._get("/setpos", params)

    def jog_start(self, joint: int, direction: str, rpm: float) -> ApiResult:
        return self._get("/jog_start", {
            "joint": self._check_joint(joint, "joint"),
            "dir": self._check_dir(direction),
            "rpm": self._check_positive(rpm, "rpm"),
        })

    def jog_stop(self, joint: Optional[int] = None) -> ApiResult:
        """Stop jog on one joint, or on all joints when joint is None."""
        if joint is None:
            return self._get("/jog_stop")
        return self._get("/jog_stop", {"joint": self._check_joint(joint, "joint")})

    def movej(self, rpm: float, j0: float = 0.0, j1: float = 0.0,
              j2: float = 0.0, j3: float = 0.0) -> ApiResult:
        """Multi-joint relative move; positive deltas = R, negative = L."""
        deltas = (float(j0), float(j1), float(j2), float(j3))
        if all(d == 0.0 for d in deltas):
            raise ValidationError("movej needs at least one non-zero jN delta")
        return self._get("/movej", {
            "rpm": self._check_positive(rpm, "rpm"),
            "j0": deltas[0], "j1": deltas[1], "j2": deltas[2], "j3": deltas[3],
        })

    def stop(self) -> ApiResult:
        return self._get("/stop")

    def estop(self) -> ApiResult:
        return self._get("/estop")

    def state(self) -> ApiResult:
        return self._get("/state")

    def uptime(self) -> ApiResult:
        return self._get("/uptime")
