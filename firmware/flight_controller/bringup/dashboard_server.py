from __future__ import annotations

import asyncio
import json
import math
import queue
import socket
import threading
import time
from collections import deque
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any
from urllib.parse import urlparse

from windows_timing import high_resolution_time

CLIENT_UPDATE_INTERVAL_S = 1.0 / 60.0
PILOT_FIELDS = frozenset({
    "type", "sequence", "client_timestamp_ms", "throttle", "roll", "pitch",
    "yaw", "arm", "estop",
})


def _finite_pilot_number(value: Any, field: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"pilot_cmd {field} must be a finite number")
    try:
        numeric = float(value)
    except OverflowError as error:
        raise ValueError(f"pilot_cmd {field} must be a finite number") from error
    if not math.isfinite(numeric):
        raise ValueError(f"pilot_cmd {field} must be a finite number")
    return numeric


def validate_pilot_cmd(message: Any) -> dict[str, Any]:
    if not isinstance(message, dict) or set(message) != PILOT_FIELDS:
        raise ValueError("pilot_cmd must contain exactly the required fields")
    sequence = message["sequence"]
    timestamp = _finite_pilot_number(
        message["client_timestamp_ms"], "client_timestamp_ms"
    )
    if (
        message["type"] != "pilot_cmd"
        or isinstance(sequence, bool)
        or not isinstance(sequence, int)
        or not 0 <= sequence <= 0xFFFFFFFFFFFFFFFF
    ):
        raise ValueError("pilot_cmd type or sequence is invalid")
    if (
        timestamp < 0
    ):
        raise ValueError("pilot_cmd client timestamp must be finite and nonnegative")
    values: dict[str, float] = {}
    for field in ("throttle", "roll", "pitch", "yaw"):
        value = _finite_pilot_number(message[field], field)
        lower = 0.0 if field == "throttle" else -1.0
        if value < lower or value > 1.0:
            raise ValueError(f"pilot_cmd {field} is outside its valid range")
        values[field] = float(value)
    if not isinstance(message["arm"], bool) or not isinstance(message["estop"], bool):
        raise ValueError("pilot_cmd arm and estop must be booleans")
    return {
        "type": "pilot_cmd",
        "sequence": sequence,
        "client_timestamp_ms": timestamp,
        **values,
        "arm": message["arm"],
        "estop": message["estop"],
    }


class _DashboardRequestHandler(SimpleHTTPRequestHandler):
    websocket_url = ""
    websocket_port = 0

    def end_headers(self) -> None:
        self.send_header("Cache-Control", "no-store")
        super().end_headers()

    def do_GET(self) -> None:
        request_path = urlparse(self.path).path
        if request_path == "/controller":
            self.path = "/controller.html"
        elif request_path == "/dashboard-config.json":
            host_header = self.headers.get("Host", "")
            request_host = urlparse(f"//{host_header}").hostname
            if request_host:
                formatted_host = (
                    f"[{request_host}]" if ":" in request_host else request_host
                )
                websocket_url = f"ws://{formatted_host}:{self.websocket_port}/ws"
            else:
                websocket_url = self.websocket_url
            payload = json.dumps({
                "websocket_url": websocket_url,
                "websocket_port": self.websocket_port,
            }).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(payload)))
            self.end_headers()
            self.wfile.write(payload)
            return
        super().do_GET()

    def log_message(self, format: str, *args: Any) -> None:
        pass


class TelemetryWebSocketServer:
    def __init__(
        self,
        host: str,
        port: int,
        pilot_control_enabled: bool = True,
        http_port: int = 8766,
        allowed_origin_hosts: set[str] | None = None,
    ):
        self.host = host
        self.port = port
        self.http_port = http_port
        self.allowed_origin_hosts = {
            host.lower(),
            "localhost",
            "127.0.0.1",
            "::1",
        } if host not in ("0.0.0.0", "") else {
            "localhost", "127.0.0.1", "::1",
        }
        if allowed_origin_hosts is not None:
            self.allowed_origin_hosts.update(
                item.lower() for item in allowed_origin_hosts
            )
        self.pilot_control_enabled = pilot_control_enabled
        self._loop: asyncio.AbstractEventLoop | None = None
        self._server: Any = None
        self._clients: dict[asyncio.Event, dict[str, str]] = {}
        self._latest: dict[str, dict[str, Any]] = {}
        self._thread: threading.Thread | None = None
        self._ready = threading.Event()
        self._startup_cancelled = threading.Event()
        self._rate_lock = threading.Lock()
        self._pending_lock = threading.Lock()
        self._pilot_message_lock = threading.Lock()
        self._pending: dict[str, tuple[str, dict[str, Any], str | None]] = {}
        self._flush_scheduled = False
        self._received_times: deque[float] = deque()
        self._pilot_messages: queue.Queue[dict[str, Any]] = queue.Queue(maxsize=8)
        self._pilot_safety_messages: deque[dict[str, Any]] = deque()
        self._pilot_owner: Any = None
        self._pilot_waiters: deque[Any] = deque()
        self._pilot_rtt_lock = threading.Lock()
        self._pilot_rtt_ms: float | None = None
        self._startup_error: Exception | None = None
        self.running = False

    def start(self, timeout: float = 3.0) -> bool:
        self._thread = threading.Thread(target=self._run, name="uav-dashboard-ws", daemon=True)
        self._thread.start()
        if not self._ready.wait(timeout):
            self._startup_error = TimeoutError("WebSocket server startup timed out")
            self._startup_cancelled.set()
            self._thread.join(timeout=2.0)
            return False
        if self._startup_error is not None:
            print(f"Dashboard WebSocket unavailable: {self._startup_error}")
            return False
        return self.running

    def _run(self) -> None:
        loop = asyncio.new_event_loop()
        self._loop = loop
        asyncio.set_event_loop(loop)
        try:
            import websockets

            self._server = loop.run_until_complete(
                websockets.serve(
                    self._handle_client,
                    self.host,
                    self.port,
                    max_size=4096,
                    max_queue=1,
                    write_limit=4096,
                    compression=None,
                    ping_interval=20,
                    ping_timeout=20,
                    close_timeout=1,
                )
            )
            self.running = True
        except Exception as error:
            self._startup_error = error
            self._ready.set()
            loop.close()
            return

        self._ready.set()
        if self._startup_cancelled.is_set():
            self._server.close()
            loop.run_until_complete(self._server.wait_closed())
            self.running = False
            loop.close()
            return
        try:
            loop.run_forever()
        finally:
            self.running = False
            pending = asyncio.all_tasks(loop)
            for task in pending:
                task.cancel()
            if pending:
                loop.run_until_complete(asyncio.gather(*pending, return_exceptions=True))
            loop.run_until_complete(loop.shutdown_asyncgens())
            loop.close()

    async def _handle_client(self, websocket: Any, path: str | None = None) -> None:
        import websockets

        request = getattr(websocket, "request", None)
        request_path = path
        if request_path is None:
            request_path = getattr(request, "path", None)
        if request_path is None:
            request_path = getattr(websocket, "path", None)
        if request_path is None or urlparse(request_path).path != "/ws":
            await websocket.close(code=1008, reason="Use /ws")
            return
        headers = (
            getattr(request, "headers", None)
            or getattr(websocket, "request_headers", {})
        )
        origin = headers.get("Origin")
        if origin is not None and not self._origin_is_allowed(
            origin, headers.get("Host", "")
        ):
            await websocket.close(code=1008, reason="Origin not allowed")
            return
        pending: dict[str, str] = {}
        ready = asyncio.Event()
        self._clients[ready] = pending
        snapshot_messages = tuple(self._latest.values())
        last_pilot_sequence = -1

        async def send_messages() -> None:
            for message in snapshot_messages:
                snapshot = {**message, "snapshot": True}
                await websocket.send(json.dumps(snapshot, separators=(",", ":")))
            while True:
                await ready.wait()
                await asyncio.sleep(CLIENT_UPDATE_INTERVAL_S)
                messages = tuple(pending.values())
                pending.clear()
                ready.clear()
                for message in messages:
                    await websocket.send(message)

        async def receive_actions() -> None:
            nonlocal last_pilot_sequence
            async for raw_message in websocket:
                try:
                    message = json.loads(raw_message)
                except (json.JSONDecodeError, TypeError):
                    await websocket.send(json.dumps({
                        "type": "pilot_result",
                        "ok": False,
                        "message": "Action must be valid JSON.",
                    }))
                    continue
                if isinstance(message, dict) and message.get("type") == "pilot_claim":
                    if set(message) != {"type"}:
                        await websocket.send(json.dumps({
                            "type": "pilot_status",
                            "owner": False,
                            "message": "Malformed pilot claim.",
                        }))
                    elif not self.pilot_control_enabled:
                        await websocket.send(json.dumps({
                            "type": "pilot_status",
                            "owner": False,
                            "message": "Web-controller input is disabled in this HIL mode.",
                        }))
                    elif self._pilot_owner is None or self._pilot_owner is websocket:
                        self._pilot_owner = websocket
                        self._queue_pilot_message({
                            "event": "connect",
                            "received_at": high_resolution_time(),
                        })
                        await websocket.send(json.dumps({
                            "type": "pilot_status",
                            "owner": True,
                            "message": "Pilot control granted.",
                        }))
                    else:
                        if websocket not in self._pilot_waiters:
                            self._pilot_waiters.append(websocket)
                        await websocket.send(json.dumps({
                            "type": "pilot_status",
                            "owner": False,
                            "message": "Another controller currently owns the pilot lock.",
                        }))
                    continue
                if isinstance(message, dict) and message.get("type") == "pilot_cmd":
                    if websocket is not self._pilot_owner:
                        await websocket.send(json.dumps({
                            "type": "pilot_status",
                            "owner": False,
                            "message": "This connection is read-only.",
                        }))
                        continue
                    try:
                        command = validate_pilot_cmd(message)
                        if command["sequence"] <= last_pilot_sequence:
                            raise ValueError("pilot_cmd sequence must increase")
                    except ValueError as error:
                        self._queue_pilot_message({
                            "event": "invalid",
                            "reason": str(error),
                            "received_at": high_resolution_time(),
                        })
                        await websocket.send(json.dumps({
                            "type": "pilot_result",
                            "ok": False,
                            "message": str(error),
                        }))
                        continue
                    last_pilot_sequence = command["sequence"]
                    command["received_at"] = high_resolution_time()
                    self._queue_pilot_message({"event": "command", **command})
                    await websocket.send(json.dumps({
                        "type": "pilot_ack",
                        "sequence": command["sequence"],
                        "client_timestamp_ms": command["client_timestamp_ms"],
                    }))
                    continue
                if isinstance(message, dict) and message.get("type") == "pilot_reset":
                    if set(message) != {"type"}:
                        await websocket.send(json.dumps({
                            "type": "pilot_result",
                            "ok": False,
                            "message": "Malformed ESTOP reset request.",
                        }))
                    elif websocket is not self._pilot_owner:
                        await websocket.send(json.dumps({
                            "type": "pilot_status",
                            "owner": False,
                            "message": "This connection is read-only.",
                        }))
                    else:
                        self._queue_pilot_message({
                            "event": "reset",
                            "received_at": high_resolution_time(),
                        })
                        await websocket.send(json.dumps({
                            "type": "pilot_result",
                            "ok": True,
                            "message": "ESTOP reset request received.",
                        }))
                    continue
                if isinstance(message, dict) and message.get("type") == "pilot_rtt":
                    valid_report = (
                        websocket is self._pilot_owner
                        and set(message) == {"type", "sequence", "rtt_ms"}
                        and isinstance(message.get("sequence"), int)
                        and not isinstance(message.get("sequence"), bool)
                        and 0 <= message["sequence"] <= last_pilot_sequence
                        and isinstance(message.get("rtt_ms"), (int, float))
                        and not isinstance(message.get("rtt_ms"), bool)
                        and 0 <= message["rtt_ms"] <= 60_000
                        and math.isfinite(message["rtt_ms"])
                    )
                    if valid_report:
                        with self._pilot_rtt_lock:
                            self._pilot_rtt_ms = float(message["rtt_ms"])
                    else:
                        await websocket.send(json.dumps({
                            "type": "pilot_rtt_status",
                            "ok": False,
                            "message": "Pilot RTT report is invalid or not from the owner.",
                        }))
                    continue
                await websocket.send(json.dumps({
                    "type": "pilot_result",
                    "ok": False,
                    "message": "Unsupported WebSocket message.",
                }))

        sender = asyncio.create_task(send_messages())
        receiver = asyncio.create_task(receive_actions())
        closed = asyncio.create_task(websocket.wait_closed())
        try:
            await asyncio.wait(
                (sender, receiver, closed), return_when=asyncio.FIRST_COMPLETED
            )
        except websockets.ConnectionClosed:
            pass
        finally:
            sender.cancel()
            receiver.cancel()
            closed.cancel()
            await asyncio.gather(sender, receiver, closed, return_exceptions=True)
            self._clients.pop(ready, None)
            self._pilot_waiters = deque(
                waiter for waiter in self._pilot_waiters if waiter is not websocket
            )
            if self._pilot_owner is websocket:
                self._pilot_owner = None
                with self._pilot_rtt_lock:
                    self._pilot_rtt_ms = None
                self._queue_pilot_message({
                    "event": "disconnect",
                    "received_at": high_resolution_time(),
                })
                while self._pilot_waiters:
                    waiter = self._pilot_waiters.popleft()
                    self._pilot_owner = waiter
                    try:
                        await waiter.send(json.dumps({
                            "type": "pilot_status",
                            "owner": True,
                            "message": "Pilot control handed off.",
                        }))
                    except websockets.ConnectionClosed:
                        self._pilot_owner = None
                        continue
                    self._queue_pilot_message({
                        "event": "connect",
                        "received_at": high_resolution_time(),
                    })
                    break

    def _queue_pilot_message(self, message: dict[str, Any]) -> None:
        priority = (
            message.get("event") in ("connect", "disconnect", "invalid", "reset")
            or (
                message.get("event") == "command"
                and message.get("estop") is True
            )
        )
        with self._pilot_message_lock:
            if priority:
                if (
                    message.get("event") in ("disconnect", "invalid")
                    or (
                        message.get("event") == "command"
                        and message.get("estop") is True
                    )
                ):
                    while True:
                        try:
                            self._pilot_messages.get_nowait()
                        except queue.Empty:
                            break
                self._pilot_safety_messages.append(message)
                return
            try:
                self._pilot_messages.put_nowait(message)
            except queue.Full:
                try:
                    self._pilot_messages.get_nowait()
                except queue.Empty:
                    pass
                try:
                    self._pilot_messages.put_nowait(message)
                except queue.Full:
                    return

    def _origin_is_allowed(self, origin: str, request_host: str) -> bool:
        parsed_origin = urlparse(origin)
        try:
            origin_port = parsed_origin.port
        except ValueError:
            return False
        request_hostname = urlparse(f"//{request_host}").hostname
        origin_hostname = parsed_origin.hostname
        if (
            parsed_origin.scheme != "http"
            or origin_hostname is None
            or request_hostname is None
            or origin_port != self.http_port
            or parsed_origin.path not in ("", "/")
            or parsed_origin.query
            or parsed_origin.fragment
            or parsed_origin.username is not None
            or parsed_origin.password is not None
        ):
            return False
        if origin_hostname.lower() not in self.allowed_origin_hosts:
            return False
        loopback_hosts = {"localhost", "127.0.0.1", "::1"}
        if origin_hostname.lower() == request_hostname.lower():
            return True
        if (
            origin_hostname.lower() in loopback_hosts
            and request_hostname.lower() in loopback_hosts
        ):
            return True
        return False

    def _publish(
        self,
        message: dict[str, Any],
        pending_key: str,
        cache_key: str | None = None,
    ) -> bool:
        loop = self._loop
        if not self.running or loop is None:
            return False
        encoded = json.dumps(message, separators=(",", ":"))
        try:
            with self._pending_lock:
                self._pending[pending_key] = (encoded, message, cache_key)
                if self._flush_scheduled:
                    return True
                self._flush_scheduled = True
            loop.call_soon_threadsafe(self._flush_pending)
        except RuntimeError as error:
            with self._pending_lock:
                self._flush_scheduled = False
            print(f"Dashboard telemetry forwarding unavailable: {error}")
            return False
        return True

    def _flush_pending(self) -> None:
        with self._pending_lock:
            messages = tuple(self._pending.values())
            self._pending.clear()
            self._flush_scheduled = False
        for encoded, message, cache_key in messages:
            if cache_key is not None:
                self._latest[cache_key] = message
            for ready, pending in tuple(self._clients.items()):
                pending_key = (
                    message["kind"] if message["type"] == "telemetry" else
                    message["type"] if message["type"] == "simulation_state" else
                    message["type"]
                )
                pending[pending_key] = encoded
                ready.set()

    def publish_telemetry(self, packet: str, kind: str) -> bool:
        now = high_resolution_time()
        with self._rate_lock:
            self._received_times.append(now)
            while self._received_times and now - self._received_times[0] > 1.0:
                self._received_times.popleft()
            rate_hz = len(self._received_times)
        return self._publish(
            {
                "type": "telemetry",
                "kind": kind,
                "packet": packet,
                "received_at": time.time(),
                "rate_hz": rate_hz,
            },
            pending_key=kind,
            cache_key=kind,
        )

    def publish_invalid(self, packet: str) -> bool:
        return self._publish(
            {"type": "invalid", "packet": packet, "received_at": time.time()},
            pending_key="invalid",
        )

    def publish_simulation_state(self, state: dict[str, Any]) -> bool:
        return self._publish(
            {
                "type": "simulation_state",
                "state": state,
                "received_at": time.time(),
            },
            pending_key="simulation_state",
            cache_key="simulation_state",
        )

    def get_pilot_message(self) -> dict[str, Any] | None:
        with self._pilot_message_lock:
            if self._pilot_safety_messages:
                return self._pilot_safety_messages.popleft()
            try:
                return self._pilot_messages.get_nowait()
            except queue.Empty:
                return None

    def get_pilot_rtt_ms(self) -> float | None:
        with self._pilot_rtt_lock:
            return self._pilot_rtt_ms

    def stop(self) -> None:
        loop = self._loop
        if loop is None:
            if self._thread is not None:
                self._thread.join(timeout=2.0)
            return
        if not self.running:
            self._startup_cancelled.set()
            if not loop.is_closed():
                loop.call_soon_threadsafe(loop.stop)
            if self._thread is not None:
                self._thread.join(timeout=2.0)
            return

        async def close_server() -> None:
            if self._server is not None:
                self._server.close()
                await self._server.wait_closed()

        try:
            asyncio.run_coroutine_threadsafe(close_server(), loop).result(timeout=2.0)
        except (RuntimeError, TimeoutError) as error:
            print(f"Dashboard WebSocket shutdown issue: {error}")
        loop.call_soon_threadsafe(loop.stop)
        if self._thread is not None:
            self._thread.join(timeout=2.0)


class DashboardService:
    def __init__(
        self,
        directory: Path,
        host: str = "127.0.0.1",
        http_port: int = 8766,
        websocket_port: int = 8765,
        pilot_control_enabled: bool = True,
    ):
        self.directory = directory
        self.host = host
        self.http_port = http_port
        self.websocket_port = websocket_port
        self.websocket = TelemetryWebSocketServer(
            host, websocket_port,
            pilot_control_enabled=pilot_control_enabled,
            http_port=http_port,
        )
        self._http: ThreadingHTTPServer | None = None
        self._http_thread: threading.Thread | None = None
        self.http_running = False

    @property
    def websocket_running(self) -> bool:
        return self.websocket.running

    def _client_host(self) -> str:
        if self.host not in ("0.0.0.0", ""):
            return self.host
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
                probe.connect(("192.0.2.1", 80))
                return probe.getsockname()[0]
        except OSError:
            return socket.gethostbyname(socket.gethostname())

    @property
    def controller_url(self) -> str:
        return f"http://{self._client_host()}:{self.http_port}/controller"

    @property
    def dashboard_url(self) -> str:
        return f"http://{self._client_host()}:{self.http_port}/"

    def start(self) -> None:
        client_host = self._client_host()
        self.websocket.allowed_origin_hosts.add(client_host.lower())
        self.websocket.start()
        try:
            handler_type = type(
                "ConfiguredDashboardRequestHandler",
                (_DashboardRequestHandler,),
                {
                    "websocket_url": f"ws://{client_host}:{self.websocket_port}/ws",
                    "websocket_port": self.websocket_port,
                },
            )
            handler = partial(handler_type, directory=str(self.directory))
            self._http = ThreadingHTTPServer((self.host, self.http_port), handler)
            self._http_thread = threading.Thread(
                target=self._http.serve_forever,
                name="uav-dashboard-http",
                daemon=True,
            )
            self._http_thread.start()
        except (OSError, RuntimeError) as error:
            print(f"Dashboard HTTP server unavailable: {error}")
            if self._http is not None:
                self._http.server_close()
                self._http = None
            self.websocket.stop()
            return
        self.http_running = True
        print(f"Web / Mobile Controller: {self.controller_url}")

    def publish_telemetry(self, packet: str, kind: str) -> bool:
        if not self.websocket_running:
            return False
        return self.websocket.publish_telemetry(packet, kind)

    def publish_invalid(self, packet: str) -> bool:
        if not self.websocket_running:
            return False
        return self.websocket.publish_invalid(packet)

    def publish_simulation_state(self, state: dict[str, Any]) -> bool:
        if not self.websocket_running:
            return False
        return self.websocket.publish_simulation_state(state)

    def get_pilot_message(self) -> dict[str, Any] | None:
        return self.websocket.get_pilot_message()

    def get_pilot_rtt_ms(self) -> float | None:
        return self.websocket.get_pilot_rtt_ms()

    def stop(self) -> None:
        if self._http is not None:
            self._http.shutdown()
            self._http.server_close()
            self.http_running = False
        if self._http_thread is not None:
            self._http_thread.join(timeout=2.0)
        self.websocket.stop()
