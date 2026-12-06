"""Local-only SIL dashboard with synthetic telemetry and in-memory faults."""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import base64
import hashlib
import json
import math
import select
import socket
import threading
import time

ROOT = Path(__file__).resolve().parent
START = time.monotonic()
EVENT_LOG_CAPACITY = 128
EDGE_CASES = [
    ("Communication blackout", "communications", "RecommendSafeHold"),
    ("GNSS integrity anomaly", "navigation", "RejectObservation"),
    ("RF interference / low SNR", "communications", "MarkSubsystemDegraded"),
    ("Optical link misalignment", "optical sensing", "SuppressInvalidSensorData"),
    ("Primary inertial sensor unavailable", "sensor health", "RecommendSafeHold"),
    ("Sensor timestamp discontinuity", "sensor integrity", "RejectObservation"),
    ("Cabin pressure anomaly", "environment", "RequireHumanReview"),
    ("Excessive acceleration measurement", "structural monitoring", "RequireHumanReview"),
    ("Thermal sensor excursion", "thermal monitoring", "RecommendSafeHold"),
    ("Barometric altitude disagreement", "sensor integrity", "RejectObservation"),
    ("Auxiliary bus undervoltage", "power health", "RecommendSafeHold"),
    ("Optical attenuation / fog", "optical sensing", "SuppressInvalidSensorData"),
    ("Actuator feedback stutter", "actuator health", "InhibitSimulatedOutput"),
    ("Fuel-flow sensor anomaly", "propulsion monitoring", "RequireHumanReview"),
    ("Payload latch / safety anomaly", "payload safety", "InterlockPayloadInterface"),
    ("Airframe strain / trim sensor anomaly", "structural monitoring", "RequireHumanReview"),
    ("Propulsion vibration / stall indicator", "propulsion monitoring", "RecommendSafeHold"),
    ("Passive external hazard-warning input", "passive warning", "RequireHumanReview"),
    ("Passive RF environment observation", "communications", "ObserveOnly"),
    ("Passive optical observation-quality loss", "passive perception", "MarkSubsystemDegraded"),
    ("Surface icing sensor indication", "environment", "RequireHumanReview"),
    ("Identification transponder health", "communications", "MarkSubsystemDegraded"),
    ("Engine inlet pressure transient", "propulsion monitoring", "RequireHumanReview"),
    ("Electrical transient / lightning indication", "power health", "RecommendSafeHold"),
    ("Control-surface position disagreement", "actuator health", "InhibitSimulatedOutput"),
    ("Wind-gust measurement excursion", "environment", "RequireHumanReview"),
    ("Gyroscope drift estimate", "navigation", "MarkSubsystemDegraded"),
    ("Telemetry packet flood", "cyber health", "RateLimitSimulatedIngress"),
    ("Optical irradiance saturation", "optical sensing", "SuppressInvalidSensorData"),
    ("Hydraulic pressure sensor anomaly", "actuator health", "InhibitSimulatedOutput"),
    ("Relative separation safety threshold", "collision safety", "RequireHumanReview"),
    ("Runway surface anomaly", "ground safety", "RequireHumanReview"),
    ("Energy reserve depleted", "energy monitoring", "RecommendSafeHold"),
    ("Cryptographic operation latency", "secure telemetry", "DisableSecureTelemetry"),
]
EDGE_CASES = [
    {"id": index + 1, "name": item[0], "domain": item[1], "response": item[2]}
    for index, item in enumerate(EDGE_CASES)
]
FAIL_SAFE_POLICIES = [
    ("Processor heartbeat timeout", "RecommendSafeHold"),
    ("Primary bus integrity failure", "IsolateLogicalDataSource"),
    ("Scheduler deadline overrun", "InvalidateTiming"),
    ("All primary sensors stale", "InvalidateStateEstimate"),
    ("Power bus undervoltage", "ShedSimulatedLoad"),
    ("Actuator feedback disagreement", "InhibitSimulatedOutput"),
    ("Unrecoverable structural-health flag", "StopSimulation"),
    ("Invalid numeric input / NaN", "RejectInput"),
    ("Telemetry age exceeded", "MarkTelemetryStale"),
    ("Clock synchronization loss", "InvalidateTimeFusion"),
    ("Authentication failure", "RejectUnauthenticatedPacket"),
    ("Memory/resource threshold exceeded", "ApplySoftwareBackpressure"),
    ("Configuration/version mismatch", "RefuseStartup"),
    ("Thermal limit exceeded", "RecommendSafeHold"),
    ("Watchdog self-test failure", "RequireMaintenanceReview"),
]
FAIL_SAFE_POLICIES = [
    {"id": index + 1, "name": item[0], "action": item[1]}
    for index, item in enumerate(FAIL_SAFE_POLICIES)
]
SENSOR_CHECKS = [
    "NaN / Infinity rejection",
    "Range validation",
    "Stale-data rejection",
    "Future-timestamp rejection",
    "Duplicate-sequence detection",
    "Timestamp-rollback detection",
    "Authentication requirement",
    "Sensor-source identity validation",
]
SCENARIO_FAULTS = {
    "gnss_spoof": {
        "label": "GNSS spoofing",
        "edge": (2,),
        "fail_safe": (),
        "sensor": (2,),
    },
    "rf_link_loss": {
        "label": "RF link loss",
        "edge": (1, 3),
        "fail_safe": (9,),
        "sensor": (3,),
    },
    "engine_stall": {
        "label": "Engine stall",
        "edge": (17,),
        "fail_safe": (),
        "sensor": (),
    },
    "wind_shear": {
        "label": "Wind shear",
        "edge": (26,),
        "fail_safe": (),
        "sensor": (),
    },
}
FAIL_SAFE_PROPAGATION = {
    1: (3,),
    2: (4,),
    3: (9,),
    4: (),
    5: (6, 12),
    6: (),
    7: (),
    8: (4,),
    9: (4,),
    10: (4, 9),
    11: (2,),
    12: (3,),
    13: (15,),
    14: (12,),
    15: (1,),
}
_active_faults = set()
_edge_events = []
_fail_safe_events = []
_sensor_events = []
_event_sequence = 0
_fault_lock = threading.Lock()
_WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"


def _entities_for_faults(active_faults):
    edge_ids = set()
    fail_safe_ids = set()
    sensor_ids = set()
    for fault in active_faults:
        if fault in SCENARIO_FAULTS:
            effects = SCENARIO_FAULTS[fault]
            edge_ids.update(effects["edge"])
            fail_safe_ids.update(effects["fail_safe"])
            sensor_ids.update(effects["sensor"])
        elif fault.startswith("edge:"):
            edge_ids.add(int(fault.split(":", 1)[1]))
        elif fault.startswith("fail_safe:"):
            fail_safe_ids.add(int(fault.split(":", 1)[1]))
        elif fault.startswith("sensor:"):
            sensor_ids.add(int(fault.split(":", 1)[1]))
    propagated_ids = set()
    for policy_id in fail_safe_ids:
        propagated_ids.update(FAIL_SAFE_PROPAGATION[policy_id])
    return edge_ids, fail_safe_ids, propagated_ids, sensor_ids


def _fault_is_allowed(fault):
    if not isinstance(fault, str):
        return False
    if fault in SCENARIO_FAULTS:
        return True
    try:
        kind, raw_id = fault.split(":", 1)
        entity_id = int(raw_id)
    except (ValueError, TypeError):
        return False
    return (
        (kind == "edge" and 1 <= entity_id <= len(EDGE_CASES))
        or (kind == "fail_safe" and 1 <= entity_id <= len(FAIL_SAFE_POLICIES))
        or (kind == "sensor" and 1 <= entity_id <= len(SENSOR_CHECKS))
    )


def _append_event(log, event):
    log.append(event)
    if len(log) > EVENT_LOG_CAPACITY:
        del log[0]


def _record_fault_events(fault, enabled):
    global _event_sequence
    edge_ids, fail_safe_ids, propagated_ids, sensor_ids = _entities_for_faults({fault})
    for entity_id in sorted(edge_ids):
        _event_sequence += 1
        _append_event(_edge_events, {
            "sequence": _event_sequence,
            "id": entity_id,
            "state": "INJECTED" if enabled else "CLEARED",
            "fault": fault,
        })
    for entity_id in sorted(fail_safe_ids | propagated_ids):
        _event_sequence += 1
        _append_event(_fail_safe_events, {
            "sequence": _event_sequence,
            "id": entity_id,
            "state": "INJECTED" if enabled else "CLEARED",
            "propagated": entity_id in propagated_ids and entity_id not in fail_safe_ids,
            "fault": fault,
        })
    for check_id in sorted(sensor_ids):
        _event_sequence += 1
        _append_event(_sensor_events, {
            "sequence": _event_sequence,
            "id": check_id,
            "state": "INJECTED" if enabled else "CLEARED",
            "fault": fault,
        })


def telemetry():
    """Return synthetic SIL display values, never connected engine state."""
    started_ns = time.perf_counter_ns()
    t = time.monotonic() - START
    with _fault_lock:
        active_faults = sorted(_active_faults)
        edge_events = list(_edge_events)
        fail_safe_events = list(_fail_safe_events)
        sensor_events = list(_sensor_events)
    edge_ids, fail_safe_ids, propagated_ids, sensor_ids = _entities_for_faults(active_faults)
    fault_set = set(active_faults)
    gust_active = "wind_shear" in fault_set or 26 in edge_ids
    engine_stall = "engine_stall" in fault_set or 17 in edge_ids
    rf_loss = "rf_link_loss" in fault_set
    communication_latency_ms = 115.0 if rf_loss else 14.0 + 2.0 * math.sin(t / 4.0)
    packet_loss_pct = 78.0 if rf_loss else 0.2 + 0.1 * math.sin(t / 6.0)
    edge_case_status = [
        {
            "id": item["id"],
            "name": item["name"],
            "domain": item["domain"],
            "status": "ACTIVE" if item["id"] in edge_ids else "NOMINAL",
            "severity": "CRITICAL" if item["id"] in edge_ids else "NOMINAL",
            "risk_score": 95.0 if item["id"] in edge_ids else round(4.0 + 2.0 * math.sin(t / 8.0), 2),
            "response": item["response"],
        }
        for item in EDGE_CASES
    ]
    fail_safe_status = [
        {
            "id": item["id"],
            "name": item["name"],
            "action": item["action"],
            "status": (
                "ACTIVE" if item["id"] in fail_safe_ids else
                "PROPAGATED" if item["id"] in propagated_ids else "NOMINAL"
            ),
        }
        for item in FAIL_SAFE_POLICIES
    ]
    sensor_status = [
        {
            "id": index + 1,
            "name": name,
            "status": "FAILED" if index + 1 in sensor_ids else "PASSED",
        }
        for index, name in enumerate(SENSOR_CHECKS)
    ]
    supervisor_state = "READY_FOR_SIMULATION"
    if 13 in fail_safe_ids or 15 in fail_safe_ids or sensor_ids:
        supervisor_state = "STARTUP_INHIBITED"
    elif 7 in fail_safe_ids:
        supervisor_state = "SIMULATION_STOPPED"
    elif fail_safe_ids or propagated_ids:
        supervisor_state = "SAFE_HOLD_LATCHED"
    elif any(
        item["id"] in edge_ids and item["response"] in {
            "RecommendSafeHold", "InhibitSimulatedOutput",
            "InterlockPayloadInterface", "RequireHumanReview",
            "DisableSecureTelemetry",
        }
        for item in EDGE_CASES
    ):
        supervisor_state = "SAFE_HOLD_LATCHED"
    active_policy_actions = {
        item["action"] for item in FAIL_SAFE_POLICIES
        if item["id"] in fail_safe_ids | propagated_ids
    }
    policy_conflict = len(active_policy_actions) > 1
    body = {
        "schema_version": 2,
        "timestamp_s": round(t, 3),
        "sequence": int(t * 50),
        "temperature_c": round(28.0 + 0.4 * math.sin(t / 9.0), 2),
        "bus_voltage_v": round((21.5 if engine_stall else 24.0) + 0.1 * math.sin(t / 7.0), 2),
        "snr_db": round((4.0 if rf_loss else 22.0) + 0.5 * math.sin(t / 5.0), 2),
        "link_state": "SIMULATED_DOWN" if rf_loss else "SIMULATED_UP",
        "roll_deg": round(5.0 * math.sin(t / 4.0) + (9.0 * math.sin(t * 1.7) if gust_active else 0.0), 2),
        "pitch_deg": round(2.0 * math.sin(t / 6.0) - (3.0 if engine_stall else 0.0), 2),
        "yaw_deg": round((t * 2.0) % 360.0, 2),
        "airspeed_m_s": round((16.0 if engine_stall else 24.0) + 0.8 * math.sin(t / 3.0), 2),
        "altitude_m": round(120.0 + 1.5 * math.sin(t / 8.0) - (0.25 * t if engine_stall else 0.0), 2),
        "latitude_deg": round(0.01 * math.sin(t / 40.0), 7),
        "longitude_deg": round(0.01 * math.cos(t / 40.0), 7),
        "ekf_covariance": [0.25, 0.25, 0.64],
        "pqc_link_status": "NOT_CONNECTED",
        "active_faults": active_faults,
        "fault_options": {
            "scenarios": [
                {"key": key, "label": value["label"]}
                for key, value in SCENARIO_FAULTS.items()
            ],
            "edges": [
                {"key": "edge:%d" % item["id"], "label": "EC-%02d · %s" % (item["id"], item["name"])}
                for item in EDGE_CASES
            ],
            "fail_safe": [
                {"key": "fail_safe:%d" % item["id"], "label": "FS-%02d · %s" % (item["id"], item["name"])}
                for item in FAIL_SAFE_POLICIES
            ],
            "sensors": [
                {"key": "sensor:%d" % (index + 1), "label": "SC-%02d · %s" % (index + 1, name)}
                for index, name in enumerate(SENSOR_CHECKS)
            ],
        },
        "sensor_checks": sensor_status,
        "system_health": {
            "propulsion_health_pct": 35.0 if engine_stall else round(97.0 + 1.5 * math.sin(t / 10.0), 1),
            "battery_soc_pct": round(max(0.0, 92.0 - t * 0.015), 1),
            "structural_load_g": round(2.4 + (1.3 if gust_active else 0.0) + 0.15 * math.sin(t / 3.0), 2),
            "bus_voltage_v": round((21.5 if engine_stall else 24.0) + 0.1 * math.sin(t / 7.0), 2),
        },
        "edge_cases": edge_case_status,
        "edge_events": edge_events[-20:],
        "fail_safe_policies": fail_safe_status,
        "fail_safe_events": fail_safe_events[-20:],
        "sensor_events": sensor_events[-20:],
        "safety_supervisor": {
            "state": supervisor_state,
            "policy_conflict": policy_conflict,
            "active_policy_count": len(fail_safe_ids),
            "propagated_policy_count": len(propagated_ids - fail_safe_ids),
            "recovery_permitted": (
                not fail_safe_ids and not propagated_ids and
                not sensor_ids and not edge_ids
            ),
        },
        "communications": {
            "status": "SIMULATED_DOWN" if rf_loss else "SIMULATED_UP",
            "snr_db": round((4.0 if rf_loss else 22.0) + 0.5 * math.sin(t / 5.0), 2),
            "packet_loss_pct": round(packet_loss_pct, 2),
            "latency_ms": round(communication_latency_ms, 2),
        },
        "pqc": {
            "status": "NOT_CONNECTED",
            "provider_available": False,
            "simulation_only": True,
        },
        "performance": {
            "stream_rate_hz": 50,
            "generation_latency_ms": 0.0,
            "budget_us": 200.0,
        },
        "simulation_only": True,
        "engine_connected": False,
        "controls_engine": False,
    }
    body["performance"]["generation_latency_ms"] = round(
        (time.perf_counter_ns() - started_ns) / 1_000_000.0, 4
    )
    return body


def _websocket_frame(payload):
    data = payload.encode("utf-8")
    length = len(data)
    if length < 126:
        header = bytes((0x81, length))
    elif length <= 0xFFFF:
        header = bytes((0x81, 126)) + length.to_bytes(2, "big")
    else:
        header = bytes((0x81, 127)) + length.to_bytes(8, "big")
    return header + data


class Handler(BaseHTTPRequestHandler):
    def _send(self, status, content_type, body):
        raw = body if isinstance(body, bytes) else body.encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(raw)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(raw)

    def _start_websocket(self):
        if self.headers.get("Upgrade", "").lower() != "websocket":
            self._send(426, "application/json; charset=utf-8",
                       '{"error":"WebSocket upgrade required"}')
            return
        if self.headers.get("Sec-WebSocket-Version") != "13":
            self._send(400, "application/json; charset=utf-8",
                       '{"error":"Unsupported WebSocket version"}')
            return
        try:
            key = self.headers["Sec-WebSocket-Key"]
            decoded_key = base64.b64decode(key, validate=True)
            if len(decoded_key) != 16:
                raise ValueError("Invalid WebSocket key length")
        except (KeyError, ValueError):
            self._send(400, "application/json; charset=utf-8",
                       '{"error":"Invalid WebSocket key"}')
            return

        accept = base64.b64encode(
            hashlib.sha1((key + _WS_GUID).encode("ascii")).digest()
        ).decode("ascii")
        self.send_response(101, "Switching Protocols")
        self.send_header("Upgrade", "websocket")
        self.send_header("Connection", "Upgrade")
        self.send_header("Sec-WebSocket-Accept", accept)
        self.end_headers()
        self.wfile.flush()
        self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

        try:
            next_update = time.monotonic()
            while True:
                readable, _, exceptional = select.select([self.connection], [], [self.connection], 0)
                if exceptional or readable:
                    self.connection.recv(2)
                    break
                now = time.monotonic()
                if now < next_update:
                    time.sleep(next_update - now)
                self.connection.sendall(_websocket_frame(json.dumps(telemetry(), separators=(",", ":"))))
                next_update += 0.02
                now = time.monotonic()
                if next_update < now:
                    next_update = now + 0.02
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass

    def do_GET(self):
        if self.path == "/":
            self._send(200, "text/html; charset=utf-8",
                       (ROOT / "index.html").read_text(encoding="utf-8"))
        elif self.path == "/api/telemetry":
            self._send(200, "application/json; charset=utf-8", json.dumps(telemetry()))
        elif self.path == "/ws":
            self._start_websocket()
        elif self.path == "/health":
            self._send(200, "application/json; charset=utf-8",
                       '{"status":"ok","mode":"simulation","engine_connected":false}')
        else:
            self._send(404, "application/json; charset=utf-8", '{"error":"not found"}')

    def do_POST(self):
        if self.path == "/api/fault/clear":
            with _fault_lock:
                previous = sorted(_active_faults)
                _active_faults.clear()
                for fault in previous:
                    _record_fault_events(fault, False)
            self._send(200, "application/json; charset=utf-8",
                       json.dumps({"active_faults": [], "simulation_only": True,
                                   "controls_engine": False}))
            return
        if self.path != "/api/fault":
            self._send(404, "application/json; charset=utf-8", '{"error":"not found"}')
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if length <= 0 or length > 128:
                raise ValueError("Invalid request size")
            request = json.loads(self.rfile.read(length))
            fault = request.get("fault")
            enabled = request.get("enabled")
            if not _fault_is_allowed(fault) or not isinstance(enabled, bool):
                raise ValueError("Unknown fault or invalid enabled flag")
        except (ValueError, json.JSONDecodeError, AttributeError):
            self._send(400, "application/json; charset=utf-8",
                       '{"error":"Expected an allowed fault and boolean enabled flag"}')
            return

        with _fault_lock:
            if enabled:
                _active_faults.add(fault)
            else:
                _active_faults.discard(fault)
            _record_fault_events(fault, enabled)
            active_faults = sorted(_active_faults)
        self._send(200, "application/json; charset=utf-8",
                   json.dumps({"active_faults": active_faults,
                               "simulation_only": True,
                               "controls_engine": False}))

    def log_message(self, fmt, *args):
        print("%s - %s" % (self.address_string(), fmt % args))


def main():
    server = ThreadingHTTPServer(("127.0.0.1", 5000), Handler)
    server.daemon_threads = True
    print("SIL display-only dashboard: http://127.0.0.1:5000")
    print("Synthetic telemetry; not connected to the C++ engine or flight hardware.")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
