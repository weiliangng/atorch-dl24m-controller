"""The agent-facing surface: UDP datagrams, HTTP routes, command dispatch."""

import asyncio
import json
import socket
import tempfile
import unittest
from pathlib import Path

from atorch_dl24.device import Config, DL24M
from atorch_dl24.server import Server

from fakes import FakeLink, FakeLoad


class ServerTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.fake = FakeLoad()
        self.link = FakeLink(self.fake)
        config = Config(state_path=Path(self.tmp.name) / "state.json")
        config.press_gap = config.cursor_gap = config.burst_settle = 0.0
        config.trip_w = 1200
        self.device = DL24M(config, link=self.link)
        await self.device.calibrate()
        self.server = Server(self.device, udp_host="127.0.0.1", udp_port=0)
        urls = await self.server.start()
        self.assertIn("udp://", urls[0])
        self.port = int(urls[0].rsplit(":", 1)[1])
        self.addAsyncCleanup(self.server.close)

    async def udp(self, payload) -> dict:
        loop = asyncio.get_running_loop()

        class Client(asyncio.DatagramProtocol):
            def __init__(self):
                self.done = loop.create_future()

            def datagram_received(self, data, addr):
                if not self.done.done():
                    self.done.set_result(json.loads(data))

        transport, protocol = await loop.create_datagram_endpoint(
            Client, remote_addr=("127.0.0.1", self.port)
        )
        try:
            body = payload if isinstance(payload, bytes) else json.dumps(payload).encode()
            transport.sendto(body)
            return await asyncio.wait_for(protocol.done, 5.0)
        finally:
            transport.close()

    async def test_ping(self):
        reply = await self.udp({"id": 1, "cmd": "ping"})
        self.assertTrue(reply["ok"])
        self.assertEqual(reply["id"], 1)
        self.assertTrue(reply["result"]["pong"])

    async def test_status_has_state_and_telemetry(self):
        reply = await self.udp({"cmd": "status"})
        self.assertTrue(reply["ok"])
        self.assertEqual(reply["result"]["telemetry"]["voltage_v"], 23.6)
        self.assertEqual(reply["state"]["setpoint_w"], 0.0)

    async def test_set_then_status_over_udp(self):
        reply = await self.udp({"id": "a", "cmd": "set", "watts": 30})
        self.assertTrue(reply["ok"], reply)
        self.assertEqual(reply["result"]["setpoint_w"], 30.0)
        self.assertTrue(reply["result"]["measurement"]["match"])
        self.assertEqual(reply["state"]["setpoint_w"], 30.0)
        self.assertFalse(reply["state"]["conducting"])

    async def test_on_and_off(self):
        await self.udp({"cmd": "set", "watts": 30})
        on = await self.udp({"cmd": "on"})
        self.assertTrue(on["ok"], on)
        self.assertTrue(on["result"]["conducting"])
        off = await self.udp({"cmd": "off"})
        self.assertTrue(off["ok"], off)
        self.assertFalse(off["result"]["conducting"])

    async def test_plain_words_are_accepted(self):
        reply = await self.udp(b"status\n")
        self.assertTrue(reply["ok"])

    async def test_unknown_command(self):
        reply = await self.udp({"cmd": "explode"})
        self.assertFalse(reply["ok"])
        self.assertEqual(reply["error"]["type"], "unknown_command")
        self.assertIn("status", reply["error"]["commands"])

    async def test_bad_argument(self):
        reply = await self.udp({"cmd": "set"})
        self.assertFalse(reply["ok"])
        self.assertEqual(reply["error"]["type"], "bad_argument")

    async def test_batch_request(self):
        reply = await self.udp([{"cmd": "ping"}, {"cmd": "status"}])
        self.assertEqual(len(reply["replies"]), 2)
        self.assertTrue(all(item["ok"] for item in reply["replies"]))

    async def test_limits_are_configurable(self):
        reply = await self.udp({"cmd": "limits", "max_w": 120, "trip_w": 140})
        self.assertTrue(reply["ok"])
        self.assertEqual(reply["result"]["max_w"], 120.0)
        placed = await self.udp({"cmd": "set", "watts": 500})
        self.assertEqual(placed["result"]["setpoint_w"], 120.0)

    async def test_help_lists_commands(self):
        reply = await self.udp({"cmd": "help"})
        for name in ("set", "status", "align", "recover", "watch"):
            self.assertIn(name, reply["result"]["commands"])

    async def test_http_status_and_cmd(self):
        status, payload = await self.server._http_route("GET", "/status", b"")
        self.assertEqual(status, 200)
        self.assertTrue(payload["ok"])
        self.assertIn("telemetry", payload["result"])

        body = json.dumps({"cmd": "set", "watts": 25}).encode()
        status, payload = await self.server._http_route("POST", "/cmd", body)
        self.assertEqual(status, 200)
        self.assertEqual(payload["result"]["setpoint_w"], 25.0)

    async def test_http_shorthand(self):
        status, payload = await self.server._http_route("GET", "/set?watts=15&run=1", b"")
        self.assertEqual(status, 200)
        self.assertTrue(payload["result"]["measurement"]["match"])
        self.assertTrue(payload["state"]["conducting"])

    async def test_http_rejects_bad_json(self):
        status, payload = await self.server._http_route("POST", "/cmd", b"{nope")
        self.assertEqual(status, 400)
        self.assertFalse(payload["ok"])

    async def test_http_unknown_route(self):
        status, _ = await self.server._http_route("GET", "/nope", b"")
        self.assertEqual(status, 404)

    async def test_dashboard_is_served(self):
        status, payload, ctype = await self.server._http_dispatch("GET", "/", b"")
        self.assertEqual(status, 200)
        self.assertTrue(ctype.startswith("text/html"))
        self.assertIn(b"<!doctype html", payload.lower())
        self.assertIn(b"Load ON", payload)
        self.assertIn(b"/cmd", payload)

    async def test_watch_streams_telemetry(self):
        loop = asyncio.get_running_loop()

        class Client(asyncio.DatagramProtocol):
            def __init__(self):
                self.queue = asyncio.Queue()

            def datagram_received(self, data, addr):
                self.queue.put_nowait(json.loads(data))

        transport, protocol = await loop.create_datagram_endpoint(
            Client, remote_addr=("127.0.0.1", self.port)
        )
        try:
            transport.sendto(
                json.dumps({"cmd": "watch", "seconds": 1.0, "interval": 0.2}).encode()
            )
            first = await asyncio.wait_for(protocol.queue.get(), 5.0)
            self.assertTrue(first["ok"])
            event = await asyncio.wait_for(protocol.queue.get(), 5.0)
            self.assertEqual(event["event"], "telemetry")
            self.assertIn("telemetry", event)
        finally:
            transport.close()


class DispatchTests(unittest.IsolatedAsyncioTestCase):
    async def test_errors_are_structured(self):
        from atorch_dl24.server import Handler

        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        config = Config(state_path=Path(tmp.name) / "state.json")
        config.press_gap = config.cursor_gap = config.burst_settle = 0.0
        device = DL24M(config, link=FakeLink(FakeLoad()))
        handler = Handler(device)
        reply = await handler.dispatch({"cmd": "press", "button": "sideways"})
        self.assertFalse(reply["ok"])
        self.assertEqual(reply["error"]["type"], "bad_argument")
        reply = await handler.dispatch({"cmd": "stop"})
        self.assertTrue(reply["ok"])


if __name__ == "__main__":
    unittest.main()
