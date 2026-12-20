"""Check the safety-critical fields in the draft ROS interface schemas."""

from pathlib import Path
import unittest


MESSAGES = Path(__file__).resolve().parents[3] / "ros2/smoothie_interfaces/msg"
SERVICES = MESSAGES.parent / "srv"


class CommonInterfaceTests(unittest.TestCase):
    def fields(self, name):
        path = MESSAGES / (name + ".msg")
        self.assertTrue(path.is_file(), f"missing interface schema: {path}")
        return {line.split("#", 1)[0].strip() for line in path.read_text().splitlines()}

    def test_command_identity_and_bounded_expiry_are_present(self):
        fields = self.fields("CommandHeader")
        self.assertTrue({"uint16 interface_major", "uint8[16] expected_boot_id",
                         "uint32 registry_generation", "RequestKey request",
                         "LeaseRef lease", "uint32 valid_for_ms"} <= fields)
        self.assertTrue({"uint8[16] client_session", "uint64 sequence"}
                        <= self.fields("RequestKey"))
        self.assertTrue({"uint8[16] boot_id", "uint64 lease_id", "uint32 epoch"}
                        <= self.fields("LeaseRef"))

    def test_receipt_identifies_ingress_without_claiming_completion(self):
        fields = self.fields("Receipt")
        self.assertTrue({"uint8 QUEUED=0", "uint8 DUPLICATE=1", "uint8 REJECTED=2",
                         "uint8 ingress", "uint16 status", "RequestKey request",
                         "string<=96 detail"} <= fields)

    def test_operation_and_result_are_distinct_from_receipt(self):
        self.assertTrue({"uint8[16] boot_id", "uint64 sequence"}
                        <= self.fields("OperationId"))
        self.assertTrue({"uint16 status", "string<=96 detail", "bool reboot_required"}
                        <= self.fields("Result"))

    def test_typed_settings_keep_text_bounded(self):
        self.assertTrue({"uint8 kind", "bool bool_value", "int64 integer_value",
                         "float64 real_value", "string<=96 text_value"}
                        <= self.fields("SettingValue"))
        self.assertTrue({"string<=32 name", "SettingValue value"}
                        <= self.fields("NamedValue"))

    def test_samples_distinguish_monotonic_and_synchronized_time(self):
        self.assertTrue({"builtin_interfaces/Time ros_time", "uint64 monotonic_ms",
                         "uint64 snapshot_sequence", "bool time_synchronized"}
                        <= self.fields("SampleStamp"))

    def test_axis_targets_name_a_bounded_resource(self):
        self.assertTrue({"string<=32 resource_id", "float64 position"}
                        <= self.fields("AxisTarget"))

    def test_status_codes_are_unique_and_cover_failure_stages(self):
        fields = self.fields("Status")
        constants = {entry.split()[1].split("=", 1)[0]: int(entry.split("=", 1)[1])
                     for entry in fields if entry.startswith("uint16 ") and "=" in entry}
        self.assertEqual(constants.get("OK"), 0)
        self.assertEqual(constants.get("PENDING"), 1)
        self.assertEqual(constants.get("HISTORY_EXPIRED"), 15)
        self.assertEqual(constants.get("NOT_READY"), 22)
        self.assertEqual(len(constants), 23)
        self.assertEqual(set(constants.values()), set(range(23)))

    def test_move_has_bounded_targets_and_returns_an_ingress_receipt(self):
        path = SERVICES / "Move.srv"
        self.assertTrue(path.is_file(), f"missing interface schema: {path}")
        parts = path.read_text().split("---")
        self.assertEqual(len(parts), 2)
        request, response = ({line.split("#", 1)[0].strip() for line in part.splitlines()}
                             for part in parts)
        self.assertTrue({"CommandHeader header", "string<=32 coordinate_frame",
                         "AxisTarget[<=6] targets", "float64 linear_speed",
                         "float64 angular_speed", "uint32 max_duration_ms"} <= request)
        self.assertIn("Receipt receipt", response)

    def test_lease_control_uses_request_identity_and_receipt(self):
        path = SERVICES / "Control.srv"
        self.assertTrue(path.is_file(), f"missing interface schema: {path}")
        parts = path.read_text().split("---")
        self.assertEqual(len(parts), 2)
        request, response = ({line.split("#", 1)[0].strip() for line in part.splitlines()}
                             for part in parts)
        self.assertTrue({"uint8 ACQUIRE=1", "uint8 RENEW=2", "uint8 RELEASE=3",
                         "CommandHeader header", "uint8 operation",
                         "string<=32 client_label", "uint32 requested_duration_ms"} <= request)
        self.assertIn("Receipt receipt", response)

    def test_request_lookup_has_boot_scoped_key_and_typed_outcome(self):
        path = SERVICES / "GetRequest.srv"
        self.assertTrue(path.is_file(), f"missing interface schema: {path}")
        parts = path.read_text().split("---")
        self.assertEqual(len(parts), 2)
        request, response = ({line.split("#", 1)[0].strip() for line in part.splitlines()}
                             for part in parts)
        self.assertTrue({"RequestKey request", "uint8[16] expected_boot_id"} <= request)
        self.assertTrue({"Result result", "RequestOutcome outcome"} <= response)
        self.assertTrue({"RequestKey request", "Result result", "OperationId operation",
                         "LeaseRef lease", "NamedValue[<=8] actual_options",
                         "uint8 apply_stage", "uint64 retention_deadline_ms"}
                        <= self.fields("RequestOutcome"))
        self.assertTrue({"uint8 ADMISSION_PENDING=0", "uint8 ADMISSION_ACCEPTED=1",
                         "uint8 ADMISSION_REJECTED=2"} <= self.fields("RequestOutcome"))

    def test_resource_discovery_uses_bounded_generation_scoped_pages(self):
        path = SERVICES / "ListResources.srv"
        self.assertTrue(path.is_file(), f"missing interface schema: {path}")
        parts = path.read_text().split("---")
        self.assertEqual(len(parts), 2)
        request, response = ({line.split("#", 1)[0].strip() for line in part.splitlines()}
                             for part in parts)
        self.assertTrue({"uint32 generation", "uint16 cursor", "string<=32 family"} <= request)
        self.assertTrue({"Result result", "uint32 generation", "uint16 total",
                         "uint16 next_cursor", "bool more",
                         "ResourceDescriptor[<=4] resources"} <= response)
        self.assertTrue({"string<=32 id", "string<=32 family", "string<=32 parent",
                         "NamedValue[<=8] limits", "bool readback_supported",
                         "bool local_rule_owned", "uint32 handle_generation"}
                        <= self.fields("ResourceDescriptor"))

    def test_device_info_exposes_boot_schema_and_board_provenance(self):
        path = SERVICES / "GetInfo.srv"
        self.assertTrue(path.is_file(), f"missing interface schema: {path}")
        parts = path.read_text().split("---")
        self.assertEqual(len(parts), 2)
        request, response = ({line.split("#", 1)[0].strip() for line in part.splitlines()}
                             for part in parts)
        self.assertIn("uint16 interface_major", request)
        self.assertTrue({"Result result", "FirmwareInfo info"} <= response)
        self.assertTrue({"uint8[16] boot_id", "uint16 interface_major", "uint16 interface_minor",
                         "string<=64 schema_digest", "string<=64 source_commit",
                         "string<=32 board_variant", "string<=32 board_source",
                         "uint32 config_generation"} <= self.fields("FirmwareInfo"))

    def test_safety_and_lifecycle_services_return_receipts(self):
        expected = {
            "CancelOperation": {"CommandHeader header", "OperationId operation"},
            "SetLifecycle": {"CommandHeader header", "uint8 operation",
                             "uint8 ACTIVATE=1", "uint8 DEACTIVATE=2"},
            "FaultControl": {"CommandHeader header", "uint8 operation", "uint32 fault_id",
                             "uint8 CLEAR=1"},
            "MotionControl": {"CommandHeader header", "uint8 operation", "OperationId operation_id",
                               "uint8 HOLD=1", "uint8 RESUME=2", "uint8 STOP=3", "uint8 FAULT_HALT=4"},
        }
        for name, fields in expected.items():
            with self.subTest(service=name):
                path = SERVICES / (name + ".srv")
                self.assertTrue(path.is_file(), f"missing interface schema: {path}")
                parts = path.read_text().split("---")
                self.assertEqual(len(parts), 2)
                request, response = ({line.split("#", 1)[0].strip() for line in part.splitlines()}
                                     for part in parts)
                self.assertTrue(fields <= request)
                self.assertIn("Receipt receipt", response)

    def test_operation_lookup_and_events_include_terminal_state_and_gap_counter(self):
        path = SERVICES / "GetOperation.srv"
        self.assertTrue(path.is_file(), f"missing interface schema: {path}")
        parts = path.read_text().split("---")
        self.assertEqual(len(parts), 2)
        request, response = ({line.split("#", 1)[0].strip() for line in part.splitlines()}
                             for part in parts)
        self.assertIn("OperationId operation", request)
        self.assertTrue({"Result result", "OperationStatus status"} <= response)
        self.assertTrue({"OperationId operation", "RequestKey request", "uint8 state",
                         "float32 progress", "bool progress_known", "Result result",
                         "uint64 completed_fence", "bool position_known",
                         "NamedValue[<=8] details"} <= self.fields("OperationStatus"))
        self.assertTrue({"uint64 event_sequence", "OperationStatus status",
                         "uint64 overflow_count"} <= self.fields("OperationEvent"))

    def test_operation_status_can_report_bounded_gcode_output_and_truncation(self):
        self.assertTrue({"string<=256 output_tail", "bool output_truncated"} <= self.fields("OperationStatus"))

    def test_family_commands_have_bounded_typed_requests_and_receipts(self):
        expected = {
            "Home": {"string<=32[<=6] axis_ids", "uint32 max_duration_ms"},
            "MotorControl": {"string<=32 resource_id", "uint16 microsteps", "NamedValue[<=8] options"},
            "HeaterControl": {"string<=32 resource_id", "float64 target_celsius", "uint32 timeout_ms"},
            "Probe": {"string<=32 resource_id", "string<=32 axis_id", "float64 max_travel"},
            "Level": {"string<=32 resource_id", "NamedValue[<=8] options", "uint32 timeout_ms"},
            "OutputControl": {"string<=32 resource_id", "bool digital_value", "float64 power"},
            "Gpio": {"string<=32 resource_id", "uint8 operation", "bool value"},
            "ExtruderControl": {"string<=32 resource_id", "NamedValue[<=8] options"},
            "ToolControl": {"string<=32 resource_id", "float64 power", "NamedValue[<=8] options"},
            "RunCycle": {"string<=32 resource_id", "NamedValue[<=8] options", "uint32 timeout_ms"},
            "JobControl": {"string<=96 path", "OperationId operation_id", "uint32 timeout_ms"},
            "SetSetting": {"string<=32 name", "SettingValue value", "uint32 expected_generation"},
            "SaveSettings": {"uint32 expected_generation", "string<=32[<=8] setting_ids"},
            "SendGcode": {"string<=120 line"},
        }
        for name, fields in expected.items():
            with self.subTest(service=name):
                path = SERVICES / (name + ".srv")
                self.assertTrue(path.is_file(), f"missing interface schema: {path}")
                parts = path.read_text().split("---")
                self.assertEqual(len(parts), 2)
                request, response = ({line.split("#", 1)[0].strip() for line in part.splitlines()}
                                     for part in parts)
                self.assertTrue((fields | {"CommandHeader header"}) <= request)
                self.assertIn("Receipt receipt", response)

    def test_settings_and_job_listing_are_bounded_read_only_queries(self):
        expected = {
            "GetSetting": ({"string<=32 name", "uint8 view", "uint32 expected_generation"},
                           {"Result result", "SettingValue value", "bool writable",
                            "bool restart_required", "bool persistence_supported"}),
            "ListJobs": ({"uint32 generation", "uint16 cursor"},
                         {"Result result", "uint32 generation", "uint16 next_cursor",
                          "bool more", "string<=96[<=8] paths"}),
        }
        for name, (request_fields, response_fields) in expected.items():
            with self.subTest(service=name):
                path = SERVICES / (name + ".srv")
                self.assertTrue(path.is_file(), f"missing interface schema: {path}")
                parts = path.read_text().split("---")
                self.assertEqual(len(parts), 2)
                request, response = ({line.split("#", 1)[0].strip() for line in part.splitlines()}
                                     for part in parts)
                self.assertTrue(request_fields <= request)
                self.assertTrue(response_fields <= response)

    def test_machine_and_motion_snapshots_expose_freshness_and_position_quality(self):
        self.assertTrue({"SampleStamp stamp", "uint8[16] boot_id", "uint32 registry_generation",
                         "uint8 machine_state", "uint8 session_state", "uint8 position_known_mask",
                         "uint32[<=16] active_fault_ids", "bool stale"} <= self.fields("MachineState"))
        self.assertTrue({"SampleStamp stamp", "string<=32[<=6] axis_names",
                         "float64[<=6] requested_positions", "float64[<=6] step_positions",
                         "uint64 accepted_fence", "uint64 completed_fence",
                         "uint8 position_known_mask"} <= self.fields("MotionState"))
        self.assertTrue({"SampleStamp stamp", "string<=32[<=6] names",
                         "uint8[<=6] provenance", "bool[<=6] valid",
                         "bool[<=6] homed", "uint32[<=6] age_ms"}
                        <= self.fields("JointQuality"))

    def test_family_snapshots_distinguish_commanded_from_valid_feedback(self):
        expected = {
            "MotorState": {"string<=32 id", "bool enabled_command", "bool readback_valid",
                           "float64 current_command_amperes", "bool current_readback_valid"},
            "TemperatureState": {"string<=32 id", "sensor_msgs/Temperature sample",
                                 "bool sample_valid", "float64 target_celsius", "bool heater_present"},
            "InputState": {"string<=32 id", "bool raw", "bool active", "bool valid", "uint32 age_ms"},
            "OutputState": {"string<=32 id", "float64 commanded_power", "bool feedback_valid"},
            "ToolState": {"string<=32 id", "bool armed", "float64 commanded_power", "bool feedback_valid"},
            "VoltageState": {"string<=32 id", "float64 volts", "bool valid", "string<=32 scaling_provenance"},
        }
        for name, fields in expected.items():
            with self.subTest(message=name):
                self.assertTrue(fields <= self.fields(name))
                page = self.fields(name + "Array")
                self.assertTrue({"SampleStamp stamp", "uint32 registry_generation", "uint16 page_index",
                                 "uint16 page_count", "uint16 total", f"{name}[<=8] entries",
                                 "bool stale"} <= page)

    def test_job_state_distinguishes_file_progress_from_executed_completion(self):
        self.assertTrue({"OperationId operation", "string<=96 path", "uint64 bytes_processed",
                         "uint64 bytes_total", "bool progress_known", "uint8 state",
                         "bool executed_fence_complete"} <= self.fields("JobState"))

    def test_host_actions_include_result_and_operation_feedback(self):
        actions = MESSAGES.parent / "action"
        for name in ("Move", "Home", "HeaterWait", "HeaterAutotune", "Probe", "Level", "RunJob", "SelectTool"):
            with self.subTest(action=name):
                path = actions / (name + ".action")
                self.assertTrue(path.is_file(), f"missing interface schema: {path}")
                parts = path.read_text().split("---")
                self.assertEqual(len(parts), 3)
                goal, result, feedback = ({line.split("#", 1)[0].strip() for line in part.splitlines()}
                                          for part in parts)
                self.assertIn("CommandHeader header", goal)
                self.assertTrue({"Result result", "OperationStatus status"} <= result)
                self.assertIn("OperationStatus status", feedback)

    def test_action_goals_retain_their_service_request_fields(self):
        mapping = {"Move": "Move", "Home": "Home", "HeaterWait": "HeaterControl",
                   "HeaterAutotune": "HeaterControl", "Probe": "Probe", "Level": "Level",
                   "RunJob": "JobControl", "SelectTool": "ToolControl"}
        for action, service in mapping.items():
            with self.subTest(action=action):
                request = (SERVICES / (service + ".srv")).read_text().split("---", 1)[0]
                goal = (MESSAGES.parent / "action" / (action + ".action")).read_text().split("---", 1)[0]
                fields = lambda text: {line.split("#", 1)[0].strip() for line in text.splitlines()
                                       if line.split("#", 1)[0].strip() and "=" not in line.split()[-1]}
                self.assertTrue(fields(request) <= fields(goal))


if __name__ == "__main__":
    unittest.main()
