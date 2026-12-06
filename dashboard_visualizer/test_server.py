import base64
import json
import socket
import unittest
from urllib.error import HTTPError
from http.server import ThreadingHTTPServer
import threading
import time
from urllib.request import Request, urlopen
import server

class DashboardTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.httpd = ThreadingHTTPServer(("127.0.0.1", 0), server.Handler)
        cls.thread = threading.Thread(target=cls.httpd.serve_forever, daemon=True)
        cls.thread.start()
        cls.base = "http://127.0.0.1:%d" % cls.httpd.server_port

    def setUp(self):
        request = Request(self.base + "/api/fault/clear", data=b"", method="POST")
        with urlopen(request) as response:
            self.assertEqual(response.status, 200)

    @classmethod
    def tearDownClass(cls):
        cls.httpd.shutdown()
        cls.httpd.server_close()
        cls.thread.join(timeout=2)

    def test_health(self):
        self.assertEqual(self.httpd.server_address[0], "127.0.0.1")
        with urlopen(self.base + "/health") as r:
            self.assertEqual(r.status, 200)
            self.assertEqual(json.loads(r.read())["status"], "ok")

    def test_telemetry_schema(self):
        with urlopen(self.base + "/api/telemetry") as r:
            d = json.loads(r.read())
        for key in ("timestamp_s", "sequence", "temperature_c", "bus_voltage_v", "snr_db",
                    "roll_deg", "pitch_deg", "yaw_deg", "airspeed_m_s", "altitude_m",
                    "latitude_deg", "longitude_deg", "active_faults", "ekf_covariance",
                    "pqc_link_status", "simulation_only", "engine_connected"):
            self.assertIn(key, d)
        self.assertTrue(d["simulation_only"])
        self.assertFalse(d["engine_connected"])
        self.assertFalse(d["controls_engine"])
        self.assertEqual(len(d["edge_cases"]), 34)
        self.assertEqual(len(d["fail_safe_policies"]), 15)
        self.assertEqual(len(d["sensor_checks"]), 8)
        self.assertEqual(len(d["fault_options"]["edges"]), 34)
        self.assertEqual(len(d["fault_options"]["fail_safe"]), 15)
        self.assertEqual(len(d["fault_options"]["sensors"]), 8)
        self.assertIn("propulsion_health_pct", d["system_health"])
        self.assertIn("battery_soc_pct", d["system_health"])
        self.assertIn("structural_load_g", d["system_health"])
        self.assertIn("generation_latency_ms", d["performance"])
        self.assertEqual(d["performance"]["budget_us"], 200.0)
        self.assertFalse(d["pqc"]["provider_available"])

    def test_fault_toggle_is_display_only(self):
        body = json.dumps({"fault": "gnss_spoof", "enabled": True}).encode()
        request = Request(self.base + "/api/fault", data=body,
                          headers={"Content-Type": "application/json"}, method="POST")
        with urlopen(request) as r:
            result = json.loads(r.read())
        self.assertIn("gnss_spoof", result["active_faults"])
        self.assertTrue(result["simulation_only"])
        self.assertFalse(result["controls_engine"])
        with urlopen(self.base + "/api/telemetry") as r:
            data = json.loads(r.read())
        self.assertIn("gnss_spoof", data["active_faults"])
        self.assertEqual(data["edge_cases"][1]["status"], "ACTIVE")
        self.assertEqual(data["sensor_checks"][1]["status"], "FAILED")
        self.assertFalse(data["engine_connected"])

        body = json.dumps({"fault": "gnss_spoof", "enabled": False}).encode()
        request = Request(self.base + "/api/fault", data=body,
                          headers={"Content-Type": "application/json"}, method="POST")
        with urlopen(request) as r:
            self.assertNotIn("gnss_spoof", json.loads(r.read())["active_faults"])

    def test_individual_and_multiple_virtual_faults(self):
        faults = ("edge:34", "fail_safe:7", "sensor:8")
        for fault in faults:
            body = json.dumps({"fault": fault, "enabled": True}).encode()
            request = Request(self.base + "/api/fault", data=body,
                              headers={"Content-Type": "application/json"}, method="POST")
            with urlopen(request) as response:
                self.assertEqual(response.status, 200)
        with urlopen(self.base + "/api/telemetry") as response:
            data = json.loads(response.read())
        self.assertEqual(data["edge_cases"][33]["status"], "ACTIVE")
        self.assertEqual(data["fail_safe_policies"][6]["status"], "ACTIVE")
        self.assertEqual(data["sensor_checks"][7]["status"], "FAILED")
        self.assertEqual(data["safety_supervisor"]["state"], "STARTUP_INHIBITED")
        self.assertFalse(data["safety_supervisor"]["recovery_permitted"])
        self.assertTrue(data["edge_events"])
        self.assertTrue(data["fail_safe_events"])

        request = Request(self.base + "/api/fault/clear", data=b"", method="POST")
        with urlopen(request) as response:
            cleared = json.loads(response.read())
        self.assertEqual(cleared["active_faults"], [])

    def test_fault_id_bounds_and_clear_endpoint(self):
        for fault in ("edge:35", "fail_safe:16", "sensor:9", "edge:nope"):
            body = json.dumps({"fault": fault, "enabled": True}).encode()
            request = Request(self.base + "/api/fault", data=body,
                              headers={"Content-Type": "application/json"}, method="POST")
            with self.assertRaises(HTTPError) as error:
                urlopen(request)
            self.assertEqual(error.exception.code, 400)
            error.exception.close()

    def test_unknown_fault_is_rejected(self):
        for fault in ("unknown", []):
            body = json.dumps({"fault": fault, "enabled": True}).encode()
            request = Request(self.base + "/api/fault", data=body,
                              headers={"Content-Type": "application/json"}, method="POST")
            with self.assertRaises(HTTPError) as error:
                urlopen(request)
            self.assertEqual(error.exception.code, 400)
            error.exception.close()

    def test_websocket_stream(self):
        host, port = "127.0.0.1", int(self.base.rsplit(":", 1)[1])
        client = socket.create_connection((host, port), timeout=2)
        client.settimeout(2)
        key = base64.b64encode(b"0123456789abcdef").decode("ascii")
        request = (
            "GET /ws HTTP/1.1\r\nHost: %s:%d\r\nUpgrade: websocket\r\n"
            "Connection: Upgrade\r\nSec-WebSocket-Version: 13\r\n"
            "Sec-WebSocket-Key: %s\r\n\r\n" % (host, port, key)
        )

        def receive_exact(count):
            data = bytearray()
            while len(data) < count:
                data.extend(client.recv(count - len(data)))
            return data

        def receive_text_frame():
            first, second = receive_exact(2)
            self.assertEqual(first, 0x81)
            length = second & 0x7F
            if length == 126:
                length = int.from_bytes(receive_exact(2), "big")
            elif length == 127:
                length = int.from_bytes(receive_exact(8), "big")
            return receive_exact(length).decode("utf-8")

        try:
            client.sendall(request.encode("ascii"))
            response = bytearray()
            while not response.endswith(b"\r\n\r\n"):
                response.extend(client.recv(1))
            self.assertIn(b"101 Switching Protocols", response)
            self.assertIn(b"Sec-WebSocket-Accept:", response)

            start = time.monotonic()
            messages = []
            while time.monotonic() - start < 1.0:
                messages.append(json.loads(receive_text_frame()))
            rate_hz = len(messages) / (time.monotonic() - start)
            self.assertGreaterEqual(rate_hz, 45.0)
            self.assertLessEqual(rate_hz, 100.0)
            message = messages[-1]
            self.assertTrue(message["simulation_only"])
            self.assertFalse(message["engine_connected"])
        finally:
            client.close()

    def test_index(self):
        with urlopen(self.base + "/") as r:
            page = r.read().decode()
        self.assertIn("SIMULATION ONLY", page)
        self.assertIn("sensor monitor · 8 checks", page)
        self.assertIn("Edge-case registry · 34 entities", page)
        self.assertIn("Fail-safe registry · 15 policies", page)
        self.assertIn("no C++ engine or hardware is controlled", page)
        self.assertNotRegex(page, r"<script[^>]+src=")
        self.assertNotRegex(page, r"<link[^>]+href=[\"']https?://")

    def test_not_found(self):
        with self.assertRaises(HTTPError) as e:
            urlopen(self.base + "/missing")
        self.assertEqual(e.exception.code, 404)
        e.exception.close()

if __name__ == "__main__":
    unittest.main()
