import asyncio
import contextlib
import io
import json
import socket
import sys
import tempfile
import threading
import time
import urllib.request
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import websockets

from dashboard_server import DashboardService, validate_pilot_cmd


def available_port():
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


class DashboardServerTests(unittest.TestCase):
    def setUp(self):
        self.http_port = available_port()
        self.websocket_port = available_port()
        while self.websocket_port == self.http_port:
            self.websocket_port = available_port()
        dashboard_path = Path(__file__).resolve().parents[1] / "dashboard"
        self.service = DashboardService(
            dashboard_path,
            http_port=self.http_port,
            websocket_port=self.websocket_port,
        )
        self.service.start()
        self.assertTrue(self.service.http_running)
        self.assertTrue(self.service.websocket_running)

    def tearDown(self):
        self.service.stop()

    def test_controller_route_serves_mobile_controller_page(self):
        with urllib.request.urlopen(
            f"http://127.0.0.1:{self.http_port}/controller", timeout=2
        ) as response:
            html = response.read().decode("utf-8")
        self.assertIn("Mode 2", html)
        self.assertIn("EMERGENCY STOP", html)

    def test_pilot_command_validation_rejects_ranges_and_bad_types(self):
        message = {
            "type": "pilot_cmd",
            "sequence": 3,
            "client_timestamp_ms": 10.5,
            "throttle": 1.5,
            "roll": -1.5,
            "pitch": 0.25,
            "yaw": 2.0,
            "arm": False,
            "estop": False,
        }
        for field in ("throttle", "roll", "yaw"):
            with self.assertRaises(ValueError):
                validate_pilot_cmd({**message, field: message[field]})
        for field, value in (("throttle", float("nan")), ("arm", 1)):
            invalid = {**message, field: value}
            with self.assertRaises(ValueError):
                validate_pilot_cmd(invalid)

    def test_only_one_websocket_client_can_claim_pilot_control(self):
        async def verify():
            uri = f"ws://127.0.0.1:{self.websocket_port}/ws"
            async with websockets.connect(uri) as first:
                await first.send(json.dumps({"type": "pilot_claim"}))
                self.assertTrue(json.loads(await first.recv())["owner"])
                self.assertEqual(self.service.get_pilot_message()["event"], "connect")
                async with websockets.connect(uri) as second:
                    await second.send(json.dumps({"type": "pilot_claim"}))
                    self.assertFalse(json.loads(await second.recv())["owner"])
                    await second.send(json.dumps({
                        "type": "pilot_cmd", "sequence": 1,
                        "client_timestamp_ms": 10, "throttle": 0.0,
                        "roll": 0.0, "pitch": 0.0, "yaw": 0.0,
                        "arm": False, "estop": False,
                    }))
                    self.assertFalse(json.loads(await second.recv())["owner"])
                await first.send(json.dumps({
                    "type": "pilot_cmd", "sequence": 1,
                    "client_timestamp_ms": 11, "throttle": 0.3,
                    "roll": 0.0, "pitch": 0.0, "yaw": 0.0,
                    "arm": False, "estop": False,
                }))
                ack = json.loads(await first.recv())
                self.assertEqual(ack["type"], "pilot_ack")
                await first.send(json.dumps({
                    "type": "pilot_rtt", "sequence": 1, "rtt_ms": 3.5,
                }))
                deadline = time.monotonic() + 1
                while (
                    self.service.get_pilot_rtt_ms() is None
                    and time.monotonic() < deadline
                ):
                    await asyncio.sleep(0.005)
                self.assertEqual(self.service.get_pilot_rtt_ms(), 3.5)
                messages = []
                deadline = time.monotonic() + 1
                while len(messages) < 2 and time.monotonic() < deadline:
                    pilot_message = self.service.get_pilot_message()
                    if pilot_message is not None:
                        messages.append(pilot_message)
                    await asyncio.sleep(0.005)
                self.assertEqual([item["event"] for item in messages], ["command"])
                self.assertEqual(messages[0]["throttle"], 0.3)
            deadline = time.monotonic() + 1
            disconnect = None
            while disconnect is None and time.monotonic() < deadline:
                disconnect = self.service.get_pilot_message()
                await asyncio.sleep(0.005)
            self.assertEqual(disconnect["event"], "disconnect")
        asyncio.run(verify())

    def test_waiting_controller_receives_pilot_control_after_owner_disconnects(self):
        async def verify():
            uri = f"ws://127.0.0.1:{self.websocket_port}/ws"
            first = await websockets.connect(uri)
            second = await websockets.connect(uri)
            try:
                await first.send(json.dumps({"type": "pilot_claim"}))
                self.assertTrue(json.loads(await first.recv())["owner"])
                self.assertEqual(self.service.get_pilot_message()["event"], "connect")

                await second.send(json.dumps({"type": "pilot_claim"}))
                denied = json.loads(await second.recv())
                self.assertFalse(denied["owner"])

                await first.close()
                handoff = json.loads(await asyncio.wait_for(second.recv(), 1))
                self.assertEqual(handoff["type"], "pilot_status")
                self.assertTrue(handoff["owner"])

                await second.send(json.dumps({
                    "type": "pilot_cmd", "sequence": 1,
                    "client_timestamp_ms": 12, "throttle": 0.0,
                    "roll": 0.0, "pitch": 0.0, "yaw": 0.0,
                    "arm": False, "estop": False,
                }))
                acknowledgement = json.loads(await second.recv())
                self.assertEqual(acknowledgement["type"], "pilot_ack")
            finally:
                await first.close()
                await second.close()
        asyncio.run(verify())

    def test_invalid_nonfinite_pilot_command_is_queued_as_safety_event(self):
        async def verify():
            uri = f"ws://127.0.0.1:{self.websocket_port}/ws"
            async with websockets.connect(uri) as client:
                await client.send(json.dumps({"type": "pilot_claim"}))
                await client.recv()
                while self.service.get_pilot_message() is not None:
                    pass
                await client.send(
                    '{"type":"pilot_cmd","sequence":1,"client_timestamp_ms":1,'
                    '"throttle":NaN,"roll":0,"pitch":0,"yaw":0,'
                    '"arm":false,"estop":false}'
                )
                response = json.loads(await client.recv())
                self.assertFalse(response["ok"])
                message = None
                deadline = time.monotonic() + 1
                while message is None and time.monotonic() < deadline:
                    message = self.service.get_pilot_message()
                    await asyncio.sleep(0.005)
                self.assertEqual(message["event"], "invalid")
        asyncio.run(verify())

    def test_dashboard_http_and_runtime_websocket_config_are_served(self):
        with urllib.request.urlopen(f"http://127.0.0.1:{self.http_port}/", timeout=2) as response:
            html = response.read().decode("utf-8")
        self.assertIn("Interactive 3D virtual quadcopter", html)
        self.assertIn("SIMULATION ONLY", html)
        for element_id in ("stateBadge", "rollInstrument", "pitchInstrument",
                           "yawInstrument", "altitudeInstrument", "m1Bar",
                           "physicsRate", "mcuRate", "pilotRtt"):
            self.assertIn(f'id="{element_id}"', html)
        with urllib.request.urlopen(
            f"http://127.0.0.1:{self.http_port}/dashboard-config.json", timeout=2
        ) as response:
            config = json.loads(response.read())
        self.assertEqual(config["websocket_url"],
                         f"ws://127.0.0.1:{self.websocket_port}/ws")
        self.assertEqual(config["websocket_port"], self.websocket_port)

    def test_controller_includes_live_arm_gate_and_uart_diagnostics(self):
        with urllib.request.urlopen(
            f"http://127.0.0.1:{self.http_port}/controller", timeout=2
        ) as response:
            html = response.read().decode("utf-8")
        for element_id in ("armBanner", "txSequence", "pilotOwner", "mcuRxRate", "armGate"):
            self.assertIn(f'id="{element_id}"', html)

    def test_websocket_start_failure_does_not_prevent_dashboard_http(self):
        with socket.socket() as occupied:
            occupied.bind(("127.0.0.1", 0))
            occupied.listen()
            occupied_port = occupied.getsockname()[1]
            dashboard_path = Path(__file__).resolve().parents[1] / "dashboard"
            service = DashboardService(
                dashboard_path,
                http_port=available_port(),
                websocket_port=occupied_port,
            )
            try:
                service.start()
                self.assertFalse(service.websocket_running)
                self.assertTrue(service.http_running)
                self.assertFalse(service.publish_telemetry("STATUS,0,0,WAITING", "STATUS"))
                with urllib.request.urlopen(
                    f"http://127.0.0.1:{service.http_port}/", timeout=2
                ) as response:
                    self.assertEqual(response.status, 200)
            finally:
                service.stop()

    def test_mcu_telemetry_is_forwarded_unchanged_to_multiple_clients(self):
        async def verify():
            uri = f"ws://127.0.0.1:{self.websocket_port}/ws"
            async with websockets.connect(uri) as first, websockets.connect(uri) as second:
                packet = "ATTITUDE,42,1.25,-2.50,3.75"
                self.assertTrue(self.service.publish_telemetry(packet, "ATTITUDE"))
                for client in (first, second):
                    message = json.loads(await asyncio.wait_for(client.recv(), 1))
                    self.assertEqual(message["type"], "telemetry")
                    self.assertEqual(message["kind"], "ATTITUDE")
                    self.assertEqual(message["packet"], packet)
                    self.assertGreater(message["received_at"], 0)
        asyncio.run(verify())

    def test_rapid_attitude_burst_delivers_latest_value_without_replay_backlog(self):
        async def verify():
            uri = f"ws://127.0.0.1:{self.websocket_port}/ws"
            async with websockets.connect(uri) as client:
                for sequence in range(1000):
                    self.service.publish_telemetry(
                        f"ATTITUDE,{sequence},1.25,-2.50,3.75", "ATTITUDE"
                    )
                deadline = asyncio.get_running_loop().time() + 1
                message = None
                while asyncio.get_running_loop().time() < deadline:
                    candidate = json.loads(await asyncio.wait_for(
                        client.recv(), max(0.01, deadline - asyncio.get_running_loop().time())
                    ))
                    if candidate["packet"] == "ATTITUDE,999,1.25,-2.50,3.75":
                        message = candidate
                        break
                self.assertIsNotNone(message)
                self.assertEqual(message["packet"], "ATTITUDE,999,1.25,-2.50,3.75")
                with self.assertRaises(asyncio.TimeoutError):
                    await asyncio.wait_for(client.recv(), 0.05)
        asyncio.run(verify())

    def test_adjacent_attitude_motor_status_packets_are_all_delivered(self):
        async def verify():
            uri = f"ws://127.0.0.1:{self.websocket_port}/ws"
            async with websockets.connect(uri) as client:
                packets = (
                    ("ATTITUDE,42,1.25,-2.50,3.75", "ATTITUDE"),
                    ("MOTOR,42,125,250,375,500", "MOTOR"),
                    ("STATUS,1,1,OK", "STATUS"),
                )
                for packet, kind in packets:
                    self.assertTrue(self.service.publish_telemetry(packet, kind))
                received = [
                    json.loads(await asyncio.wait_for(client.recv(), 1))
                    for _ in packets
                ]
            self.assertEqual([item["packet"] for item in received],
                             [packet for packet, _ in packets])
            self.assertEqual([item["kind"] for item in received],
                             [kind for _, kind in packets])
            self.assertEqual(sorted(item["rate_hz"] for item in received),
                             [1, 2, 3])
        asyncio.run(verify())

    def test_reconnected_client_receives_latest_mcu_snapshot(self):
        packet = "MOTOR,9,10,20,30,40"
        self.assertTrue(self.service.publish_telemetry(packet, "MOTOR"))

        async def verify():
            await asyncio.sleep(0.05)
            uri = f"ws://127.0.0.1:{self.websocket_port}/ws"
            async with websockets.connect(uri) as client:
                message = json.loads(await asyncio.wait_for(client.recv(), 1))
            self.assertEqual(message["packet"], packet)
            self.assertEqual(message["kind"], "MOTOR")
        asyncio.run(verify())

    def test_hil_simulation_state_is_published_and_snapshotted(self):
        state = {
            "simulation": {"simulated": True, "altitude_m": 1.25},
            "mcu": {"commands": [400, 410, 390, 405], "armed": True},
            "phone": {"setpoint": {"roll_deg": 5.0}},
            "link": {
                "mcu_connected": True,
                "failsafe": "CLEAR",
                "timing": {"physics_hz": 497.2, "sensor_tx_hz": 99.1},
                "target_rates_hz": {"physics": 500.0, "sensor_tx": 100.0},
            },
        }
        self.assertTrue(self.service.publish_simulation_state(state))

        async def verify():
            await asyncio.sleep(0.05)
            uri = f"ws://127.0.0.1:{self.websocket_port}/ws"
            async with websockets.connect(uri) as client:
                message = json.loads(await asyncio.wait_for(client.recv(), 1))
            self.assertEqual(message["type"], "simulation_state")
            self.assertEqual(message["state"], state)
            self.assertEqual(
                message["state"]["link"]["timing"],
                {"physics_hz": 497.2, "sensor_tx_hz": 99.1},
            )
            self.assertEqual(
                message["state"]["link"]["target_rates_hz"],
                {"physics": 500.0, "sensor_tx": 100.0},
            )
            self.assertTrue(message["snapshot"])
        asyncio.run(verify())



    def test_malformed_mcu_telemetry_is_forwarded_as_diagnostic(self):
        async def verify():
            uri = f"ws://127.0.0.1:{self.websocket_port}/ws"
            async with websockets.connect(uri) as client:
                self.assertTrue(self.service.publish_invalid("ATTITUDE,4,nan,0,0"))
                message = json.loads(await asyncio.wait_for(client.recv(), 1))
                self.assertEqual(message["type"], "invalid")
                self.assertEqual(message["packet"], "ATTITUDE,4,nan,0,0")
        asyncio.run(verify())






if __name__ == "__main__":
    unittest.main()
