"""Agent-facing control surface for the DL24M.

Two transports over one command set:

* UDP, newline-free JSON datagrams: send ``{"cmd": "status"}`` to the port,
  get one JSON object back.  Fire-and-forget friendly, no session state.
* optional HTTP on a second port: ``GET /status`` and ``POST /cmd`` with the
  same JSON body, for anything that would rather use ``curl``.

Every reply carries a compact state snapshot, so a caller can act on the
result of a command without a second round trip.

Example::

    {"id": 7, "cmd": "set", "watts": 60, "run": true}
 -> {"id": 7, "ok": true, "cmd": "set", "result": {...}, "state": {...}}
"""

from __future__ import annotations

import asyncio
import json
import logging
import socket
import time
from typing import Any, Awaitable, Callable

from .device import DL24M, DeviceError

LOG = logging.getLogger(__name__)

CAPABILITIES = {
    "status": "Current telemetry, tracked setpoint and link statistics.",
    "ping": "Liveness check.",
    "help": "This command list.",
    "set": "Program the setpoint. Params: watts (float), verify (bool, default true), "
    "run (bool, default false), precision_w (0.1|1|10, default 1).",
    "on": "Switch the load on (verify=false skips the current check).",
    "off": "Switch the load off and verify no current flows.",
    "press": "Raw front-panel button. Params: button (set|ok|up|down), count (int).",
    "zero": "Drive the setpoint counter to zero using DOWN presses only.",
    "calibrate": "Learn the cursor -> watts-per-click map (~25 s, one 100 W blip).",
    "align": "Re-anchor the cursor map from one measurement (cheap self-heal).",
    "recover": "Zero the counter and re-learn everything.",
    "resync": "Compare the tracked setpoint with a measured blip.",
    "verify": "Measure the load for a short blip and compare with the setpoint.",
    "limits": "Read or set safety limits. Params: max_w, trip_w, probe_limit_w.",
    "reset": "Reset counters. Params: which (energy|capacity|runtime|all).",
    "watch": "Stream telemetry datagrams. Params: seconds (float), interval (float).",
    "stop": "Shut the server down (leaves the load off).",
}


class CommandError(Exception):
    pass


class Handler:
    def __init__(self, device: DL24M) -> None:
        self.device = device
        self.started = time.time()
        self.requests = 0
        self.last_request_at = time.time()
        self._stop: asyncio.Event | None = None

    def bind_stop(self, event: asyncio.Event) -> None:
        self._stop = event

    def compact(self) -> dict:
        status = self.device.status()
        telemetry = status.get("telemetry") or {}
        return {
            "load": status["load"],
            "conducting": status["conducting"],
            "setpoint_w": status["setpoint_w"],
            "voltage_v": telemetry.get("voltage_v"),
            "current_a": telemetry.get("current_a"),
            "power_w": telemetry.get("power_w"),
            "temperature_c": telemetry.get("temperature_c"),
            "trips": status["trip_count"],
            "calibrated": status["calibrated"],
        }

    async def dispatch(self, request: Any) -> dict:
        self.requests += 1
        self.last_request_at = time.time()
        if not isinstance(request, dict):
            return self._error(None, "bad_request", "request must be a JSON object")
        cmd = str(request.get("cmd", "")).strip().lower()
        req_id = request.get("id")
        if not cmd:
            return self._error(req_id, "bad_request", "missing 'cmd'")
        handler = getattr(self, f"cmd_{cmd}", None)
        if handler is None:
            return self._error(req_id, "unknown_command", f"unknown cmd {cmd!r}",
                               extra={"commands": sorted(CAPABILITIES)})
        try:
            result = await handler(request)
        except CommandError as exc:
            return self._error(req_id, "bad_argument", str(exc))
        except (ValueError, TypeError) as exc:
            return self._error(req_id, "bad_argument", str(exc))
        except DeviceError as exc:
            return self._error(req_id, "device_error", str(exc))
        except asyncio.TimeoutError as exc:
            return self._error(req_id, "timeout", str(exc) or "device did not answer")
        except Exception as exc:  # noqa: BLE001
            LOG.exception("command %s failed", cmd)
            return self._error(req_id, "internal_error", f"{type(exc).__name__}: {exc}")
        return {
            "id": req_id,
            "ok": True,
            "cmd": cmd,
            "result": result,
            "state": self.compact(),
        }

    @staticmethod
    def _error(req_id, kind: str, message: str, extra: dict | None = None) -> dict:
        payload = {"id": req_id, "ok": False, "error": {"type": kind, "message": message}}
        if extra:
            payload["error"].update(extra)
        return payload

    # ------------------------------------------------------------- commands

    async def cmd_ping(self, request: dict) -> dict:
        return {"pong": True, "uptime_s": round(time.time() - self.started, 1)}

    async def cmd_help(self, request: dict) -> dict:
        return {
            "commands": CAPABILITIES,
            "request": '{"id": <any>, "cmd": "<name>", ...params}',
            "note": "Every reply includes a 'state' snapshot.",
        }

    async def cmd_status(self, request: dict) -> dict:
        status = self.device.status()
        status["requests"] = self.requests
        status["uptime_s"] = round(time.time() - self.started, 1)
        return status

    async def cmd_set(self, request: dict) -> dict:
        if "watts" not in request:
            raise CommandError("'watts' is required")
        watts = float(request["watts"])
        verify = request.get("verify")
        run = bool(request.get("run", False))
        precision = float(request.get("precision_w", 1.0))
        return await self.device.set_watts(watts, verify=verify, run=run, precision_w=precision)

    async def cmd_on(self, request: dict) -> dict:
        return await self.device.load_on()

    async def cmd_off(self, request: dict) -> dict:
        return await self.device.load_off()

    async def cmd_press(self, request: dict) -> dict:
        button = str(request.get("button", "")).lower()
        count = int(request.get("count", 1))
        if not 1 <= count <= 200:
            raise CommandError("count must be 1..200")
        return await self.device.press_button(button, count)

    async def cmd_zero(self, request: dict) -> dict:
        await self.device.zero_counter()
        return {"zeroed": True, "setpoint_w": self.device.state.setpoint_w}

    async def cmd_calibrate(self, request: dict) -> dict:
        return await self.device.calibrate()

    async def cmd_resync(self, request: dict) -> dict:
        return await self.device.resync()

    async def cmd_align(self, request: dict) -> dict:
        return await self.device.align()

    async def cmd_recover(self, request: dict) -> dict:
        return await self.device.recover()

    async def cmd_verify(self, request: dict) -> dict:
        return await self.device.verify()

    async def cmd_limits(self, request: dict) -> dict:
        cfg = self.device.cfg
        for key in ("max_w", "trip_w", "probe_limit_w"):
            if key in request and request[key] is not None:
                value = float(request[key])
                if value <= 0:
                    raise CommandError(f"{key} must be positive")
                setattr(cfg, key, value)
                LOG.info("limit %s = %s", key, value)
        if cfg.trip_w <= cfg.max_w:
            LOG.warning("trip_w (%.0f) is not above max_w (%.0f)", cfg.trip_w, cfg.max_w)
        return {"max_w": cfg.max_w, "trip_w": cfg.trip_w, "probe_limit_w": cfg.probe_limit_w}

    async def cmd_reset(self, request: dict) -> dict:
        return await self.device.reset_counters(str(request.get("which", "all")))

    async def cmd_stop(self, request: dict) -> dict:
        if self._stop is not None:
            self._stop.set()
        return {"stopping": True}

    async def cmd_watch(self, request: dict) -> dict:
        seconds = float(request.get("seconds", 10.0))
        interval = float(request.get("interval", 1.0))
        if not 0 < seconds <= 3600:
            raise CommandError("seconds must be 0..3600")
        if not 0.2 <= interval <= 60:
            raise CommandError("interval must be 0.2..60")
        return {"watching": True, "seconds": seconds, "interval": interval}


class _UdpProtocol(asyncio.DatagramProtocol):
    def __init__(self, handler: Handler) -> None:
        self.handler = handler
        self.transport: asyncio.DatagramTransport | None = None
        self.tasks: set[asyncio.Task] = set()

    def connection_made(self, transport):  # noqa: ANN001
        self.transport = transport
        sock = transport.get_extra_info("socket")
        LOG.info("UDP listening on %s", sock.getsockname() if sock else "?")

    def datagram_received(self, data: bytes, addr) -> None:  # noqa: ANN001
        task = asyncio.ensure_future(self._handle(data, addr))
        self.tasks.add(task)
        task.add_done_callback(self.tasks.discard)

    async def _handle(self, data: bytes, addr) -> None:
        text = data.decode("utf-8", "replace").strip()
        if not text:
            return
        try:
            request = json.loads(text)
            if isinstance(request, list):
                replies = [await self.handler.dispatch(item) for item in request]
                await self._send({"replies": replies}, addr)
                return
        except json.JSONDecodeError:
            # allow "status" / "set 60" style one-liners for humans
            request = _parse_words(text)
        reply = await self.handler.dispatch(request)
        await self._send(reply, addr)
        watch = reply.get("result") or {}
        if reply.get("ok") and watch.get("watching"):
            task = asyncio.ensure_future(self._watch(reply["id"], watch["seconds"], watch["interval"], addr))
            self.tasks.add(task)
            task.add_done_callback(self.tasks.discard)

    async def _send(self, payload: dict, addr) -> None:  # noqa: ANN001
        if self.transport is None:
            return
        data = (json.dumps(payload) + "\n").encode()
        self.transport.sendto(data, addr)

    async def _watch(self, req_id, seconds: float, interval: float, addr) -> None:
        deadline = time.monotonic() + seconds
        sequence = 0
        while time.monotonic() < deadline:
            report = self.handler.device.link.last_report
            telemetry = report.as_dict() if report else None
            await self._send(
                {
                    "event": "telemetry",
                    "id": req_id,
                    "seq": sequence,
                    "ts": round(time.time(), 3),
                    "telemetry": telemetry,
                    "state": self.handler.compact(),
                },
                addr,
            )
            sequence += 1
            await asyncio.sleep(interval)


def _parse_words(text: str) -> dict:
    """``status`` or ``set 60 run`` -> a request dict (human convenience)."""
    words = text.split()
    if not words:
        return {}
    cmd = words[0].lower()
    request: dict = {"cmd": cmd}
    args = words[1:]
    if cmd in ("set", "verify") and args:
        try:
            request["watts"] = float(args[0])
            args = args[1:]
        except ValueError:
            pass
    for word in args:
        if word in ("run", "on"):
            request["run"] = True
        elif word in ("noverify", "no-verify"):
            request["verify"] = False
        else:
            try:
                request["watts"] = float(word)
            except ValueError:
                request.setdefault("extra", []).append(word)
    return request


class Server:
    """Owns the device and both transports."""

    def __init__(
        self,
        device: DL24M,
        udp_host: str = "127.0.0.1",
        udp_port: int = 5599,
        http_host: str | None = None,
        http_port: int | None = None,
        deadman_s: float = 0.0,
    ) -> None:
        self.device = device
        self.udp_host = udp_host
        self.udp_port = udp_port
        self.http_host = http_host
        self.http_port = http_port
        self.deadman_s = deadman_s
        self.handler = Handler(device)
        self.stop_event = asyncio.Event()
        self.handler.bind_stop(self.stop_event)
        self._udp_transport: asyncio.DatagramTransport | None = None
        self._http_server: asyncio.AbstractServer | None = None
        self._deadman_task: asyncio.Task | None = None

    async def start(self) -> list[str]:
        loop = asyncio.get_running_loop()
        transport, _ = await loop.create_datagram_endpoint(
            lambda: _UdpProtocol(self.handler),
            local_addr=(self.udp_host, self.udp_port),
            family=socket.AF_INET,
        )
        self._udp_transport = transport
        urls = [f"udp://{self.udp_host}:{transport.get_extra_info('socket').getsockname()[1]}"]
        if self.http_port:
            host = self.http_host or "127.0.0.1"
            self._http_server = await asyncio.start_server(
                self._http_client, host, self.http_port
            )
            urls.append(f"http://{host}:{self.http_port}")
        if self.deadman_s > 0:
            self._deadman_task = asyncio.ensure_future(self._deadman_loop())
        return urls

    async def serve_forever(self) -> None:
        await self.stop_event.wait()
        await self.close()

    async def close(self) -> None:
        if self._deadman_task:
            self._deadman_task.cancel()
        if self._udp_transport is not None:
            self._udp_transport.close()
            self._udp_transport = None
        if self._http_server is not None:
            self._http_server.close()
            await self._http_server.wait_closed()
            self._http_server = None
        try:
            await self.device.load_off()
        except Exception as exc:  # noqa: BLE001
            LOG.warning("could not confirm the load is off on shutdown: %s", exc)
        await self.device.close()

    async def _deadman_loop(self) -> None:
        """Cut the load if nobody has talked to us for a while."""
        while True:
            await asyncio.sleep(1.0)
            idle = time.time() - self.handler.last_request_at
            if idle > self.deadman_s and self.device.conducting:
                LOG.error(
                    "deadman: no request for %.0fs while conducting - switching off", idle
                )
                try:
                    await self.device.load_off()
                except Exception as exc:  # noqa: BLE001
                    LOG.error("deadman off failed: %s", exc)

    # ------------------------------------------------------------------ HTTP

    async def _http_client(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        ctype = "application/json"
        try:
            request_line = await asyncio.wait_for(reader.readline(), 10)
            if not request_line:
                return
            parts = request_line.decode("latin-1").split()
            method, path = (parts + ["", ""])[:2]
            headers: dict[str, str] = {}
            while True:
                line = await asyncio.wait_for(reader.readline(), 10)
                if line in (b"\r\n", b"\n", b""):
                    break
                key, _, value = line.decode("latin-1").partition(":")
                headers[key.strip().lower()] = value.strip()
            body = b""
            length = int(headers.get("content-length", "0") or 0)
            if length:
                body = await reader.readexactly(length)
            status, payload, ctype = await self._http_dispatch(method.upper(), path, body)
        except Exception as exc:  # noqa: BLE001
            status, payload = 500, {"ok": False, "error": {"type": "internal", "message": str(exc)}}
        data = payload if isinstance(payload, bytes) else (json.dumps(payload, indent=2) + "\n").encode()
        head = (
            f"HTTP/1.1 {status} {_HTTP_REASONS.get(status, 'OK')}\r\n"
            f"Content-Type: {ctype}\r\n"
            f"Content-Length: {len(data)}\r\n"
            "Cache-Control: no-store\r\n"
            "Connection: close\r\n\r\n"
        ).encode()
        writer.write(head + data)
        try:
            await writer.drain()
        finally:
            writer.close()

    async def _http_dispatch(self, method: str, path: str, body: bytes):
        """Route a request; the dashboard is HTML, everything else is JSON."""
        route = path.split("?")[0].rstrip("/") or "/"
        if route in ("/", "/ui") and method == "GET":
            from .web import INDEX_HTML

            return 200, INDEX_HTML.encode(), "text/html; charset=utf-8"
        status, payload = await self._http_route(method, path, body)
        return status, payload, "application/json"

    async def _http_route(self, method: str, path: str, body: bytes) -> tuple[int, dict]:
        route = path.split("?")[0].rstrip("/") or "/"
        if route == "/help":
            return 200, {"ok": True, "result": await self.handler.cmd_help({}),
                         "usage": "GET / for the dashboard, GET /status, POST /cmd"}
        if route == "/status" and method == "GET":
            return 200, {"ok": True, "result": await self.handler.cmd_status({}),
                         "state": self.handler.compact()}
        if route == "/cmd":
            if method != "POST":
                return 405, {"ok": False, "error": {"type": "method", "message": "use POST"}}
            try:
                request = json.loads(body or b"{}")
            except json.JSONDecodeError as exc:
                return 400, {"ok": False, "error": {"type": "bad_json", "message": str(exc)}}
            reply = await self.handler.dispatch(request)
            return (200 if reply.get("ok") else 400), reply
        # convenience: /set?watts=60&run=1
        if route in {"/set", "/on", "/off", "/press", "/verify", "/resync", "/zero", "/align", "/recover"}:
            request = {"cmd": route.lstrip("/")}
            for pair in path.partition("?")[2].split("&"):
                if not pair:
                    continue
                key, _, value = pair.partition("=")
                request[key] = _coerce(value)
            reply = await self.handler.dispatch(request)
            return (200 if reply.get("ok") else 400), reply
        return 404, {"ok": False, "error": {"type": "not_found", "message": path}}


def _coerce(value: str):
    low = value.lower()
    if low in ("true", "on", "yes", "1"):
        return True
    if low in ("false", "off", "no", "0"):
        return False
    try:
        return float(value)
    except ValueError:
        return value


_HTTP_REASONS = {200: "OK", 400: "Bad Request", 404: "Not Found", 405: "Method Not Allowed", 500: "Internal Server Error"}
