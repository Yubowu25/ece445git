"""Input validation and replay tests; no camera or serial dependency required."""
import importlib.util
import json
from pathlib import Path
import tempfile
from queue import Queue
import unittest
from unittest.mock import patch

source = Path(__file__).resolve().parents[1] / "thermal_cam" / "view.py"
spec = importlib.util.spec_from_file_location("thermal_viewer", source)
viewer = importlib.util.module_from_spec(spec)
spec.loader.exec_module(viewer)


def frame_line(value="25"):
    return "T,26," + ",".join([value] * 768)


def diagnostic_line(**changes):
    data = {"state": "DISARMED", "source": "real", "detection": "valid", "u": 15.5, "v": 11.5,
            "ex_mm": 0.0, "ey_mm": 0.0, "q1_cmd_deg": None, "q2_cmd_deg": None,
            "q1_target_deg": -56.6, "q2_target_deg": 113.2, "servo1_us": None, "servo2_us": None,
            "actual_joint_feedback": False, "calibrated": False, "pose_confirmed": False, "age_ms": 125}
    data.update(changes)
    return "D," + json.dumps(data)


class ParserTests(unittest.TestCase):
    def test_complete_frame(self):
        event = viewer.parse_line(frame_line())
        self.assertEqual(event["kind"], "frame")
        self.assertEqual(event["ta"], 26)
        self.assertEqual(len(event["px"]), 768)

    def test_corrupt_frames_are_rejected(self):
        for value in ("", "T,25,1,2", frame_line() + ",26", frame_line("oops"), frame_line("nan"), frame_line("inf"), frame_line("-inf")):
            with self.subTest(value=value[:25]):
                self.assertIsNone(viewer.parse_line(value))

    def test_nonfinite_ambient_is_rejected(self):
        self.assertIsNone(viewer.parse_line(frame_line().replace("T,26,", "T,nan,", 1)))

    def test_diagnostic_distinguishes_target_and_commanded_angles(self):
        tracking = viewer.parse_line(diagnostic_line())["tracking"]
        self.assertEqual(tracking["q1_target_deg"], -56.6)
        self.assertIsNone(tracking["q1_cmd_deg"])
        self.assertIs(tracking["actual_joint_feedback"], False)
        self.assertIs(tracking["pose_confirmed"], False)

    def test_full_firmware_telemetry_preserves_motion_flags(self):
        tracking = viewer.parse_line(diagnostic_line(motor_outputs=False, dryrun=True, stop_input_ok=False,
                                    complete_fps=8.0, x_cmd_mm=275.0, y_cmd_mm=0.0))["tracking"]
        self.assertIs(tracking["motor_outputs"], False)
        self.assertIs(tracking["dryrun"], True)
        self.assertIs(tracking["stop_input_ok"], False)
        self.assertEqual(tracking["complete_fps"], 8)

    def test_bench_commissioning_state_preserves_physical_pwm_status(self):
        tracking = viewer.parse_line(diagnostic_line(state="BENCH", motor_outputs=True, bench_joint="shoulder",
            bench_pulse_us=1500, actual_joint_feedback=False, feedback_calibrated=False, feedback_valid=False,
            detection="invalid_frame", u=None, v=None))["tracking"]
        self.assertEqual(tracking["state"], "BENCH")
        self.assertIs(tracking["motor_outputs"], True)
        self.assertEqual(tracking["bench_joint"], "shoulder")
        self.assertEqual(tracking["bench_pulse_us"], 1500)
        self.assertFalse(tracking["actual_joint_feedback"])

    def test_bench_optional_fields_reject_invalid_types(self):
        self.assertIsNone(viewer.parse_line(diagnostic_line(state="BENCH", bench_joint="wrist")))
        self.assertIsNone(viewer.parse_line(diagnostic_line(state="BENCH", bench_joint=[])))
        self.assertIsNone(viewer.parse_line(diagnostic_line(state="BENCH", bench_pulse_us=True)))
        self.assertIsNone(viewer.parse_line(diagnostic_line(state="BENCH", bench_pulse_us=float("nan"))))

    def test_complete_bench_wire_packet_retains_all_34_fields(self):
        # Matches buildStatus() in tracking_firmware.h, including uncalibrated
        # analog readbacks during camera-free single-joint commissioning.
        packet = {
            "state": "BENCH", "source": "real", "detection": "invalid_frame",
            "u": None, "v": None, "ex_mm": None, "ey_mm": None,
            "q1_cmd_deg": None, "q2_cmd_deg": None, "servo1_us": 1500.0, "servo2_us": None,
            "q1_target_deg": None, "q2_target_deg": None, "actual_joint_feedback": False,
            "q1_meas_deg": None, "q2_meas_deg": None, "feedback_valid": False,
            "feedback_calibrated": False, "feedback_age_ms": 20,
            "feedback1_mv": 1200.0, "feedback2_mv": 1400.0,
            "joint1_error_deg": None, "joint2_error_deg": None, "calibrated": False,
            "pose_confirmed": False, "motor_outputs": True, "dryrun": False,
            "stop_input_ok": True, "age_ms": 0, "complete_fps": 0.0,
            "x_cmd_mm": 275.0, "y_cmd_mm": 0.0, "bench_joint": "shoulder", "bench_pulse_us": 1500.0,
        }
        tracking = viewer.parse_line("D," + json.dumps(packet))["tracking"]
        self.assertEqual(len(packet), 34)
        self.assertEqual(tracking, packet)

    def test_null_values_for_missing_target(self):
        event = viewer.parse_line(diagnostic_line(detection="no_target", u=None, v=None, ex_mm=None, ey_mm=None))
        self.assertEqual(event["tracking"]["detection"], "no_target")

    def test_invalid_diagnostic_is_rejected(self):
        for value in ("D,{", "D,[]", diagnostic_line(state="OTHER"), diagnostic_line(source="unknown"),
                      diagnostic_line(detection="unknown"), diagnostic_line(u=32), diagnostic_line(v=-1),
                      diagnostic_line(u=None), diagnostic_line(q1_cmd_deg=float("nan")),
                      diagnostic_line(ex_mm=True), diagnostic_line(actual_joint_feedback="true"),
                      diagnostic_line(age_ms=-1), diagnostic_line(calibrated="yes")):
            with self.subTest(value=value):
                self.assertIsNone(viewer.parse_line(value))

    def test_calibrated_physical_measurements_are_accepted(self):
        tracking = viewer.parse_line(diagnostic_line(actual_joint_feedback=True, feedback_valid=True,
            feedback_calibrated=True, feedback_age_ms=20, q1_meas_deg=-56.3, q2_meas_deg=113.0,
            feedback1_mv=1200, feedback2_mv=1400, joint1_error_deg=.3, joint2_error_deg=-.2))["tracking"]
        self.assertIs(tracking["actual_joint_feedback"], True)
        self.assertIs(tracking["feedback_valid"], True)
        self.assertEqual(tracking["q1_meas_deg"], -56.3)
        self.assertEqual(tracking["feedback1_mv"], 1200)

    def test_uncalibrated_feedback_keeps_adc_readings_without_angles(self):
        tracking = viewer.parse_line(diagnostic_line(actual_joint_feedback=True, feedback_valid=False,
            feedback_calibrated=False, feedback_age_ms=20, q1_meas_deg=None, q2_meas_deg=None,
            feedback1_mv=1200, feedback2_mv=1400))["tracking"]
        self.assertIsNone(tracking["q1_meas_deg"])
        self.assertIsNone(tracking["q2_meas_deg"])
        self.assertFalse(tracking["feedback_valid"])
        self.assertEqual(tracking["feedback2_mv"], 1400)

    def test_explicit_uncalibrated_feedback_differs_from_legacy_camera_telemetry(self):
        legacy = viewer.parse_line(diagnostic_line())["tracking"]
        current = viewer.parse_line(diagnostic_line(actual_joint_feedback=False,
            feedback_calibrated=False, feedback_valid=False, feedback1_mv=1200, feedback2_mv=1400))["tracking"]
        self.assertIsNone(legacy["feedback_calibrated"])
        self.assertIs(current["feedback_calibrated"], False)
        self.assertEqual(current["feedback1_mv"], 1200)

    def test_simulation_cannot_claim_physical_joint_measurements(self):
        self.assertIsNone(viewer.parse_line(diagnostic_line(source="sim", actual_joint_feedback=True)))
        tracking = viewer.parse_line(diagnostic_line(source="sim", actual_joint_feedback=False))["tracking"]
        self.assertFalse(tracking["actual_joint_feedback"])

    def test_feedback_fields_require_finite_numbers_and_boolean_flags(self):
        for field in ("q1_meas_deg", "q2_meas_deg", "feedback_age_ms", "feedback1_mv", "feedback2_mv",
                      "joint1_error_deg", "joint2_error_deg"):
            for value in (float("nan"), float("inf"), True, "10"):
                with self.subTest(field=field, value=value):
                    self.assertIsNone(viewer.parse_line(diagnostic_line(**{field: value})))
        self.assertIsNone(viewer.parse_line(diagnostic_line(feedback_age_ms=-1)))
        for field in ("actual_joint_feedback", "feedback_valid", "feedback_calibrated"):
            for value in (0, 1, "true", None):
                with self.subTest(field=field, value=value):
                    self.assertIsNone(viewer.parse_line(diagnostic_line(**{field: value})))

    def test_wrong_json_field_types_do_not_crash_reader(self):
        for field in ("state", "source", "detection"):
            for value in ([], {}, 42, None):
                with self.subTest(field=field, value=value):
                    self.assertIsNone(viewer.parse_line(diagnostic_line(**{field: value})))
        self.assertIsNone(viewer.parse_line(diagnostic_line(ex_mm=10**400)))

    def test_comments_and_unknown_messages(self):
        self.assertEqual(viewer.parse_line("# camera found\n"), {"kind": "note", "note": "camera found"})
        self.assertIsNone(viewer.parse_line("unknown message"))


class StateTests(unittest.TestCase):
    def setUp(self):
        viewer.times.clear()
        viewer.state.update(version=0, seq=0, ta=None, px=None, fps=0, note="waiting", tracking=None,
                            frame_at=None, tracking_at=None)

    def test_only_frames_increment_frame_count(self):
        viewer.process_line(frame_line(), now=0)
        viewer.process_line(diagnostic_line(), now=.01)
        viewer.process_line("# note", now=.02)
        self.assertEqual(viewer.state["seq"], 1)
        self.assertEqual(viewer.state["version"], 3)
        self.assertEqual(viewer.state["note"], "note")
        self.assertEqual(viewer.state["tracking_at"], .01)

    def test_note_without_frame_changes_version(self):
        viewer.set_note("camera disconnected")
        self.assertEqual(viewer.state["version"], 1)
        self.assertEqual(viewer.state["seq"], 0)

    def test_frame_rate_uses_frames_not_diagnostics(self):
        viewer.process_line(frame_line(), now=100)
        viewer.process_line(diagnostic_line(), now=100.05)
        viewer.process_line(frame_line(), now=100.125)
        self.assertAlmostEqual(viewer.state["fps"], 8)
        json.dumps(viewer.state, allow_nan=False)

    def test_invalid_input_does_not_change_state(self):
        before = dict(viewer.state)
        self.assertFalse(viewer.process_line("T,bad"))
        self.assertEqual(viewer.state, before)

    def test_replay_preserves_diagnostics(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "session.txt"
            lines = ["# start", frame_line(), diagnostic_line(), "# finish"]
            path.write_text("\n".join(lines) + "\n", encoding="ascii")
            self.assertEqual([line.strip() for line in viewer.replay_lines(path)], lines)
            with patch.object(viewer.time, "sleep"):
                viewer.replay(path)
            self.assertEqual(viewer.state["seq"], 1)
            self.assertEqual(viewer.state["tracking"]["detection"], "valid")
            self.assertIn("REPLAY finished", viewer.state["note"])

    def test_empty_looped_replay_does_not_spin(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "empty.txt"
            path.write_text("# no camera data\n", encoding="ascii")
            viewer.replay(path, loop=True)
            self.assertIn("no valid thermal frames", viewer.state["note"])

    def test_display_demo_is_finite_and_honest(self):
        for t in (0, 1, 10, 100):
            thermal, diagnostic = viewer.demo_frame(t)
            self.assertEqual(len(viewer.parse_line(thermal)["px"]), 768)
            tracking = viewer.parse_line(diagnostic)["tracking"]
            self.assertEqual(tracking["source"], "sim")
            self.assertEqual(tracking["state"], "DISARMED")
            self.assertIsNone(tracking["q1_cmd_deg"])
            self.assertIs(tracking["actual_joint_feedback"], False)


class ConsoleTests(unittest.TestCase):
    def test_commands_are_ascii_and_have_one_line_ending(self):
        pending = Queue()
        viewer.queue_command("source sim", pending)
        viewer.queue_command("  sim tip 20 12\r\n", pending)
        viewer.queue_command("a" * 254, pending)
        self.assertEqual(pending.get_nowait(), b"source sim\n")
        self.assertEqual(pending.get_nowait(), b"sim tip 20 12\n")
        self.assertEqual(pending.get_nowait(), b"a" * 254 + b"\n")

    def test_injections_controls_nonascii_and_long_commands_rejected(self):
        for command in ("", " ", "arm\nstop", "arm\rstop", "arm\n\n", "arm\x00", "arm\t", "sim \u00b0", "a" * 255, None):
            with self.subTest(command=command):
                pending = Queue()
                with self.assertRaises(ValueError):
                    viewer.queue_command(command, pending)
                self.assertTrue(pending.empty())

    def test_queue_capacity_is_bounded(self):
        pending = Queue(maxsize=1)
        viewer.queue_command("help", pending)
        with self.assertRaises(ValueError):
            viewer.queue_command("status", pending)

    def test_only_serial_reader_drains_validated_commands(self):
        class Serial:
            def __init__(self):
                self.writes = []
            def write(self, data):
                self.writes.append(data)
                return len(data)
        pending, serial = Queue(), Serial()
        for command in ("source sim", "sim move", "dryrun"):
            viewer.queue_command(command, pending)
        viewer.send_pending(serial, pending)
        self.assertEqual(serial.writes, [b"source sim\n", b"sim move\n", b"dryrun\n"])
        self.assertTrue(pending.empty())
        self.assertEqual(pending.unfinished_tasks, 0)

    def test_failed_partial_write_is_not_requeued(self):
        class Serial:
            def write(self, data):
                return len(data) - 1
        pending = Queue()
        viewer.queue_command("arm", pending)
        with self.assertRaises(OSError):
            viewer.send_pending(Serial(), pending)
        self.assertTrue(pending.empty())

    def test_disconnect_discards_remaining_commands(self):
        pending = Queue()
        viewer.queue_command("arm", pending)
        viewer.queue_command("status", pending)
        viewer.discard_pending(pending)
        self.assertTrue(pending.empty())
        self.assertEqual(pending.unfinished_tasks, 0)


if __name__ == "__main__":
    unittest.main()
