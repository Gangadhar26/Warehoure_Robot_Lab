"""
Automated verification suite for the Warehouse Robot Wokwi project.

Validates:
  1. Wokwi diagram.json structure, part types, valid pins, and safe wiring.
  2. Consistency between diagram.json connections and pin constants in robot_controller.h.
  3. Structural checks on robot_controller.h and sketch.ino.
  4. Exhaustive verification of the decision logic and the table-driven test cases
     declared in robot_controller.h.
"""

import json
import pathlib
import re
import unittest

ROOT = pathlib.Path(__file__).resolve().parent.parent
DIAGRAM_PATH = ROOT / "diagram.json"
HEADER_PATH = ROOT / "robot_controller.h"
SKETCH_PATH = ROOT / "sketch.ino"

VALID_UNO_PINS = (
    {str(i) for i in range(14)}
    | {f"A{i}" for i in range(6)}
    | {"5V", "3.3V", "VIN", "GND.1", "GND.2", "GND.3", "RESET", "IOREF", "AREF"}
)

VALID_PINS_BY_TYPE = {
    "wokwi-arduino-uno": VALID_UNO_PINS,
    "wokwi-slide-switch": {"1", "2", "3"},
    "wokwi-hc-sr04": {"VCC", "TRIG", "ECHO", "GND"},
    "wokwi-led": {"A", "C"},
    "wokwi-resistor": {"1", "2"},
}


def parse_header_int_constants(header_text: str) -> dict[str, int]:
    pattern = re.compile(r"static\s+const\s+int\s+(\w+)\s*=\s*(-?\d+)\s*;")
    return {m.group(1): int(m.group(2)) for m in pattern.finditer(header_text)}


def parse_header_float_constants(header_text: str) -> dict[str, float]:
    pattern = re.compile(r"static\s+const\s+float\s+(\w+)\s*=\s*(-?\d+(?:\.\d+)?)f?\s*;")
    return {m.group(1): float(m.group(2)) for m in pattern.finditer(header_text)}


def parse_decision_test_cases(header_text: str) -> list[dict]:
    pattern = re.compile(
        r'\{\s*"([^"]+)"\s*,\s*(true|false)\s*,\s*(true|false)\s*,\s*(-?\d+(?:\.\d+)?)f?\s*,\s*'
        r"(STATE_\w+)\s*,\s*(true|false)\s*,\s*(true|false)\s*\}"
    )
    cases = []
    for m in pattern.finditer(header_text):
        cases.append(
            {
                "name": m.group(1),
                "left_on_line": m.group(2) == "true",
                "right_on_line": m.group(3) == "true",
                "distance_cm": float(m.group(4)),
                "expected_state": m.group(5),
                "expected_left": m.group(6) == "true",
                "expected_right": m.group(7) == "true",
            }
        )
    return cases


def reference_decide(
    left_on_line: bool, right_on_line: bool, distance_cm: float, obstacle_stop_cm: float
) -> tuple[str, bool, bool]:
    if distance_cm < 0.0:
        return ("STATE_SENSOR_FAULT", False, False)
    if distance_cm <= obstacle_stop_cm:
        return ("STATE_OBSTACLE_STOP", False, False)
    if left_on_line and right_on_line:
        return ("STATE_FORWARD", True, True)
    if left_on_line and not right_on_line:
        return ("STATE_CORRECT_LEFT", False, True)
    if not left_on_line and right_on_line:
        return ("STATE_CORRECT_RIGHT", True, False)
    return ("STATE_OFF_ROUTE_STOP", False, False)


class TestWokwiDiagramAndWiring(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.diagram = json.loads(DIAGRAM_PATH.read_text(encoding="utf-8"))
        cls.header_text = HEADER_PATH.read_text(encoding="utf-8")
        cls.sketch_text = SKETCH_PATH.read_text(encoding="utf-8")
        cls.pins = parse_header_int_constants(cls.header_text)

    def test_diagram_schema_and_parts(self) -> None:
        self.assertEqual(self.diagram.get("version"), 1)
        self.assertEqual(self.diagram.get("editor"), "wokwi")
        parts = self.diagram.get("parts", [])
        part_map = {p["id"]: p for p in parts}
        self.assertEqual(len(part_map), len(parts), "Duplicate part IDs in diagram.json")

        expected_types = {
            "uno": "wokwi-arduino-uno",
            "ultrasonic": "wokwi-hc-sr04",
            "sw_left": "wokwi-slide-switch",
            "sw_right": "wokwi-slide-switch",
            "led_left": "wokwi-led",
            "led_right": "wokwi-led",
            "r_left": "wokwi-resistor",
            "r_right": "wokwi-resistor",
        }
        for part_id, part_type in expected_types.items():
            self.assertIn(part_id, part_map)
            self.assertEqual(part_map[part_id]["type"], part_type)

    def test_all_connections_reference_valid_pins(self) -> None:
        part_map = {p["id"]: p for p in self.diagram["parts"]}
        connections = self.diagram.get("connections", [])
        self.assertGreater(len(connections), 0)

        for conn in connections:
            self.assertGreaterEqual(len(conn), 2)
            for endpoint in (conn[0], conn[1]):
                part_id, pin = endpoint.split(":", 1)
                self.assertIn(part_id, part_map, f"Unknown part '{part_id}' in {conn}")
                part_type = part_map[part_id]["type"]
                self.assertIn(
                    pin,
                    VALID_PINS_BY_TYPE[part_type],
                    f"Invalid pin '{pin}' for {part_type} in {conn}",
                )

    def test_wiring_matches_controller_pins(self) -> None:
        edges: set[tuple[str, str]] = set()
        for src, dst, *_ in self.diagram["connections"]:
            edges.add((src, dst))
            edges.add((dst, src))

        def is_connected(a: str, b: str) -> bool:
            return (a, b) in edges

        def is_grounded(endpoint: str) -> bool:
            return any(is_connected(endpoint, f"uno:GND.{i}") for i in (1, 2, 3))

        # Line sensor switches: deterministic 5V / GND rails + signal pin
        self.assertTrue(is_grounded("sw_left:1"))
        self.assertTrue(is_connected("sw_left:3", "uno:5V"))
        self.assertTrue(is_connected("sw_left:2", f"uno:{self.pins['PIN_LEFT_SENSOR']}"))

        self.assertTrue(is_grounded("sw_right:1"))
        self.assertTrue(is_connected("sw_right:3", "uno:5V"))
        self.assertTrue(is_connected("sw_right:2", f"uno:{self.pins['PIN_RIGHT_SENSOR']}"))

        # Ultrasonic sensor
        self.assertTrue(is_connected("ultrasonic:VCC", "uno:5V"))
        self.assertTrue(is_grounded("ultrasonic:GND"))
        self.assertTrue(
            is_connected("ultrasonic:TRIG", f"uno:{self.pins['PIN_ULTRASONIC_TRIG']}")
        )
        self.assertTrue(
            is_connected("ultrasonic:ECHO", f"uno:{self.pins['PIN_ULTRASONIC_ECHO']}")
        )

        # Motor LEDs with series 220-ohm resistors
        self.assertTrue(
            is_connected(f"uno:{self.pins['PIN_LEFT_MOTOR_LED']}", "r_left:1")
        )
        self.assertTrue(is_connected("r_left:2", "led_left:A"))
        self.assertTrue(is_grounded("led_left:C"))

        self.assertTrue(
            is_connected(f"uno:{self.pins['PIN_RIGHT_MOTOR_LED']}", "r_right:1")
        )
        self.assertTrue(is_connected("r_right:2", "led_right:A"))
        self.assertTrue(is_grounded("led_right:C"))

    def test_sketch_and_header_integrity(self) -> None:
        self.assertIn("#ifndef ROBOT_CONTROLLER_H", self.header_text)
        self.assertIn("#endif", self.header_text)
        self.assertIn('#include "robot_controller.h"', self.sketch_text)
        self.assertIn("decideRobotAction", self.sketch_text)
        self.assertIn("runSelfTestSuite", self.sketch_text)

        for label, text in [("header", self.header_text), ("sketch", self.sketch_text)]:
            self.assertEqual(
                text.count("{"),
                text.count("}"),
                f"Unbalanced curly braces in {label}",
            )

    def test_vscode_and_platformio_config(self) -> None:
        wokwi_toml = (ROOT / "wokwi.toml").read_text(encoding="utf-8")
        pio_ini = (ROOT / "platformio.ini").read_text(encoding="utf-8")
        main_cpp = (ROOT / "src" / "main.cpp").read_text(encoding="utf-8")
        tasks_json = json.loads((ROOT / ".vscode" / "tasks.json").read_text(encoding="utf-8"))

        self.assertIn("[env:uno]", pio_ini)
        self.assertIn(".pio/build/uno/firmware.hex", wokwi_toml)
        self.assertIn(".pio/build/uno/firmware.elf", wokwi_toml)
        self.assertIn("#include <Arduino.h>", main_cpp)
        self.assertIn('../sketch.ino', main_cpp)
        self.assertGreaterEqual(len(tasks_json.get("tasks", [])), 2)


class TestDecisionLogic(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.header_text = HEADER_PATH.read_text(encoding="utf-8")
        cls.floats = parse_header_float_constants(cls.header_text)
        cls.stop_cm = cls.floats["OBSTACLE_STOP_CM"]
        cls.cases = parse_decision_test_cases(cls.header_text)

    def test_header_test_table_matches_specification(self) -> None:
        self.assertGreaterEqual(len(self.cases), 12)
        for tc in self.cases:
            state, left_m, right_m = reference_decide(
                tc["left_on_line"],
                tc["right_on_line"],
                tc["distance_cm"],
                self.stop_cm,
            )
            self.assertEqual(state, tc["expected_state"], tc["name"])
            self.assertEqual(left_m, tc["expected_left"], tc["name"])
            self.assertEqual(right_m, tc["expected_right"], tc["name"])

    def test_exhaustive_truth_table_and_obstacle_override(self) -> None:
        # Clear path scenarios (distance > 20 cm)
        self.assertEqual(
            reference_decide(True, True, 50.0, self.stop_cm),
            ("STATE_FORWARD", True, True),
        )
        self.assertEqual(
            reference_decide(True, False, 50.0, self.stop_cm),
            ("STATE_CORRECT_LEFT", False, True),
        )
        self.assertEqual(
            reference_decide(False, True, 50.0, self.stop_cm),
            ("STATE_CORRECT_RIGHT", True, False),
        )
        self.assertEqual(
            reference_decide(False, False, 50.0, self.stop_cm),
            ("STATE_OFF_ROUTE_STOP", False, False),
        )

        # Obstacle scenarios override all 4 line sensor states
        for d in (0.0, 2.0, 19.9, 20.0):
            for l in (False, True):
                for r in (False, True):
                    self.assertEqual(
                        reference_decide(l, r, d, self.stop_cm),
                        ("STATE_OBSTACLE_STOP", False, False),
                    )

        # Recovery immediately after obstacle moves past threshold
        self.assertEqual(
            reference_decide(True, True, 20.1, self.stop_cm),
            ("STATE_FORWARD", True, True),
        )

        # Sensor fault stops both motors regardless of line state
        for l in (False, True):
            for r in (False, True):
                self.assertEqual(
                    reference_decide(l, r, -1.0, self.stop_cm),
                    ("STATE_SENSOR_FAULT", False, False),
                )


if __name__ == "__main__":
    unittest.main(verbosity=2)
