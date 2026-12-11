from __future__ import annotations

import ctypes
import logging
import os
import threading
import time
from ctypes import wintypes

LOGGER = logging.getLogger(__name__)
_CREATE_WAITABLE_TIMER_HIGH_RESOLUTION = 0x00000002
_TIMER_ALL_ACCESS = 0x001F0003
_WAIT_OBJECT_0 = 0
_INFINITE = 0xFFFFFFFF


def high_resolution_time() -> float:
    return time.perf_counter()


class HighResolutionWait:
    def __init__(self) -> None:
        self._kernel32 = None
        self._winmm = None
        self._timer = None
        self._busy_wait = False
        self._timer_period_requested = False
        if os.name != "nt":
            return

        self._winmm = ctypes.WinDLL("winmm", use_last_error=True)
        self._winmm.timeBeginPeriod.argtypes = (wintypes.UINT,)
        self._winmm.timeBeginPeriod.restype = wintypes.UINT
        result = self._winmm.timeBeginPeriod(1)
        if result != 0:
            raise OSError(result, "timeBeginPeriod(1) failed")
        self._timer_period_requested = True

        self._kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
        create_timer = getattr(self._kernel32, "CreateWaitableTimerExW", None)
        if create_timer is None:
            self._busy_wait = True
            LOGGER.warning(
                "High-resolution Windows timer API is unavailable; using busy waits."
            )
            return

        create_timer.argtypes = (
            wintypes.LPVOID, wintypes.LPCWSTR, wintypes.DWORD, wintypes.DWORD,
        )
        create_timer.restype = wintypes.HANDLE
        self._timer = create_timer(
            None, None, _CREATE_WAITABLE_TIMER_HIGH_RESOLUTION, _TIMER_ALL_ACCESS,
        )
        if not self._timer:
            error = ctypes.get_last_error()
            self._busy_wait = True
            LOGGER.warning(
                "High-resolution Windows timer creation failed (%s); "
                "using busy waits.",
                ctypes.WinError(error),
            )
            return

        self._kernel32.SetWaitableTimer.argtypes = (
            wintypes.HANDLE, ctypes.POINTER(ctypes.c_longlong), wintypes.LONG,
            wintypes.LPVOID, wintypes.LPVOID, wintypes.BOOL,
        )
        self._kernel32.SetWaitableTimer.restype = wintypes.BOOL
        self._kernel32.WaitForSingleObject.argtypes = (
            wintypes.HANDLE, wintypes.DWORD,
        )
        self._kernel32.WaitForSingleObject.restype = wintypes.DWORD
        self._kernel32.CloseHandle.argtypes = (wintypes.HANDLE,)
        self._kernel32.CloseHandle.restype = wintypes.BOOL

    def wait(self, stop: threading.Event, timeout_s: float) -> None:
        if timeout_s < 0:
            raise ValueError("wait timeout must be nonnegative")
        if stop.is_set() or timeout_s == 0:
            return
        if self._timer is None:
            if self._busy_wait:
                deadline = time.perf_counter() + timeout_s
                while not stop.is_set() and time.perf_counter() < deadline:
                    pass
            else:
                stop.wait(timeout_s)
            return

        due_time = ctypes.c_longlong(-max(1, int(timeout_s * 10_000_000)))
        if not self._kernel32.SetWaitableTimer(
            self._timer, ctypes.byref(due_time), 0, None, None, False,
        ):
            error = ctypes.get_last_error()
            raise OSError(error, "SetWaitableTimer failed")
        result = self._kernel32.WaitForSingleObject(self._timer, _INFINITE)
        if result != _WAIT_OBJECT_0:
            error = ctypes.get_last_error()
            raise OSError(error, "WaitForSingleObject failed for high-resolution timer")

    def close(self) -> None:
        close_error: OSError | None = None
        if self._timer is not None:
            if not self._kernel32.CloseHandle(self._timer):
                error = ctypes.get_last_error()
                close_error = OSError(error, "CloseHandle failed for high-resolution timer")
            else:
                self._timer = None
        if self._timer_period_requested:
            self._winmm.timeEndPeriod.argtypes = (wintypes.UINT,)
            self._winmm.timeEndPeriod.restype = wintypes.UINT
            result = self._winmm.timeEndPeriod(1)
            self._timer_period_requested = False
            if result != 0 and close_error is None:
                close_error = OSError(result, "timeEndPeriod(1) failed")
        if close_error is not None:
            raise close_error
