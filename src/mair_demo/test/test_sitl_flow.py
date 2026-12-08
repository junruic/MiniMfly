"""Regression tests with real ROS message/node classes and a fake MAVLink peer.

Run after sourcing ROS: python3 -m unittest discover -s src/mair_demo/test -v
with PYTHONPATH=src/mair_demo:$PYTHONPATH. No UDP endpoint is contacted.
"""
import json
import math
import unittest
from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import Mock, create_autospec, patch

import rclpy
from pymavlink.dialects.v20.common import MAVLink
from std_msgs.msg import String

from mair_demo import mavlink_helpers as helpers
from mair_demo import mission_node as mission
from mair_demo import payload_node as payload
from mair_demo.mission_items import build_initial_mission, build_target_mission
from mair_demo.target_area import target_in_bounds


ROUTE = {
    "home": {"lat": 47.0, "lon": 8.0},
    "wait": {"lat": 47.0001, "lon": 8.0001},
    "perimeter": [
        {"lat": 47.0001, "lon": 8.0},
        {"lat": 47.0001, "lon": 8.0001},
        {"lat": 47.0, "lon": 8.0001},
    ],
    "takeoff_alt_m": 5.0, "mission_alt_m": 5.0,
    "arrival_radius_m": 1.0, "stable_seconds": 2.0,
}
TARGET = {"lat": 47.00005, "lon": 8.00005}


def message(**data):
    return String(data=json.dumps(data))


def mav_message(kind, **fields):
    defaults = dict(target_system=200, target_component=0, mission_type=0)
    defaults.update(fields)
    return SimpleNamespace(
        get_type=lambda: kind, get_srcSystem=lambda: 1,
        get_srcComponent=lambda: 1, **defaults,
    )


class Clock:
    now = 100.0

    def monotonic(self):
        return self.now


class Peer:
    def __init__(self, clock, incoming):
        self.clock = clock
        self.incoming = list(incoming)
        self.target_system = self.target_component = 1
        self.source_system, self.source_component = 200, 0
        # Check the actual MAVLink 2 send signatures, not arbitrary Mock methods.
        self.mav = create_autospec(MAVLink, instance=True)
        self.set_mode = Mock()

    def mavlink20(self):
        return True

    def mode_mapping(self):
        return {"MISSION": (), "LOITER": ()}

    def recv_match(self, *, blocking, timeout=0, **kwargs):
        if not blocking:
            return None
        msg = self.incoming.pop(0) if self.incoming else None
        if msg is None:
            self.clock.now += timeout
        return msg


class TargetAreaTests(unittest.TestCase):
    def test_default_and_invalid_bounds_reject_targets(self):
        for bounds in ([0.0] * 4, [], [48.0, 47.0, 8.0, 9.0],
                       [47.0, 48.0, 9.0, 8.0], [47.0, math.nan, 8.0, 9.0],
                       [-91.0, 48.0, 8.0, 9.0]):
            self.assertFalse(target_in_bounds(TARGET, bounds))

    def test_inside_and_boundary_accepted_outside_rejected(self):
        bounds = (47.0, 47.0001, 8.0, 8.0001)
        self.assertTrue(target_in_bounds(TARGET, bounds))
        self.assertTrue(target_in_bounds(ROUTE["home"], bounds))
        self.assertTrue(target_in_bounds(ROUTE["wait"], bounds))
        for target in ({"lat": 48.0, "lon": 8.0}, {"lat": 47.0, "lon": 9.0},
                       {"lat": True, "lon": 8.0}, {"lat": math.nan, "lon": 8.0},
                       {}, None):
            self.assertFalse(target_in_bounds(target, bounds))


class HelperTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.clock_patch = patch.object(helpers, "time", self.clock)
        self.clock_patch.start()
        self.addCleanup(self.clock_patch.stop)
        self.items = build_target_mission(ROUTE, TARGET)[0]

    def requests(self, kind="MISSION_REQUEST_INT"):
        return [mav_message(kind, seq=i) for i in range(len(self.items))]

    def ack(self, result=0):
        return mav_message("MISSION_ACK", type=result)

    def test_sequence_zero_and_default_yaw(self):
        peer = Peer(self.clock, self.requests() + [self.ack()])
        self.assertTrue(helpers.upload_mission(peer, self.items))
        calls = peer.mav.mission_item_int_send.call_args_list
        self.assertEqual([c.args[2] for c in calls], [0, 1, 2, 3])
        self.assertEqual(calls[0].args[5], 1)
        self.assertEqual(calls[0].args[11], round(TARGET["lat"] * 1e7))
        for item in build_initial_mission(ROUTE)[0] + self.items:
            self.assertTrue(math.isnan(item["param4"]))
            if item["command"] == helpers.mavutil.mavlink.MAV_CMD_NAV_WAYPOINT:
                self.assertEqual(item["param2"], ROUTE["arrival_radius_m"])

    def test_initial_upload_explicitly_resets_retained_progress(self):
        with patch.object(helpers, "upload_mission", return_value=True) as upload, \
                patch.object(helpers, "set_current_items", return_value=True) as current:
            peer = Mock()
            self.assertTrue(helpers.upload_initial_mission(peer, self.items))
            current.assert_called_once_with(peer, 0)
            current.return_value = False
            self.assertFalse(helpers.upload_initial_mission(peer, self.items))
            current.reset_mock()
            upload.return_value = False
            self.assertFalse(helpers.upload_initial_mission(peer, self.items))
            current.assert_not_called()

    def test_count_and_middle_and_final_item_retries(self):
        requests = self.requests()
        peer = Peer(self.clock, [None, requests[0], None, *requests[1:], None, self.ack()])
        self.assertTrue(helpers.upload_mission(peer, self.items))
        self.assertEqual(peer.mav.mission_count_send.call_count, 2)
        seqs = [c.args[2] for c in peer.mav.mission_item_int_send.call_args_list]
        self.assertEqual(seqs, [0, 0, 1, 2, 3, 3])

    def test_count_timeout_is_bounded(self):
        peer = Peer(self.clock, [])
        self.assertFalse(helpers.upload_mission(peer, self.items))
        self.assertEqual(peer.mav.mission_count_send.call_count, 3)
        self.assertEqual(self.clock.now, 106.0)

    def test_disabling_count_retry_does_not_disable_item_retry(self):
        peer = Peer(self.clock, [self.requests()[0], None, *self.requests()[1:], self.ack()])
        self.assertTrue(helpers.upload_mission(peer, self.items, retry_initial_count=False))
        self.assertEqual(peer.mav.mission_item_int_send.call_count, 5)

    def test_legacy_request_sends_float_coordinates(self):
        peer = Peer(self.clock, self.requests("MISSION_REQUEST") + [self.ack()])
        self.assertTrue(helpers.upload_mission(peer, self.items))
        self.assertEqual(peer.mav.mission_item_send.call_args_list[0].args[11], TARGET["lat"])
        peer.mav.mission_item_int_send.assert_not_called()

    def test_wrong_recipient_ignored_and_early_ack_rejected(self):
        wrong = mav_message("MISSION_ACK", type=0, target_system=250)
        peer = Peer(self.clock, [wrong, *self.requests(), self.ack()])
        self.assertTrue(helpers.upload_mission(peer, self.items))
        for incoming in ([self.ack()], [*self.requests(), self.ack(1)],
                         [mav_message("MISSION_REQUEST_INT", seq=4)]):
            self.assertFalse(helpers.upload_mission(Peer(self.clock, incoming), self.items))

    def test_legacy_set_current_retries_until_matching_confirmation(self):
        peer = Peer(self.clock, [mav_message("MISSION_CURRENT", seq=1), None,
                                 mav_message("MISSION_CURRENT", seq=2)])
        self.assertTrue(helpers.set_current_items(peer, 2))
        self.assertEqual(peer.mav.mission_set_current_send.call_count, 2)
        peer.mav.mission_set_current_send.assert_called_with(1, 1, 2)
        peer.mav.command_long_send.assert_not_called()

    def test_mode_temporary_rejection_retries_and_requires_heartbeat(self):
        ack = mav_message("COMMAND_ACK", command=176, result=1)
        hb = mav_message("HEARTBEAT", mode="MISSION")
        peer = Peer(self.clock, [ack, None, hb])
        with patch.object(helpers.mavutil, "mode_string_v10", side_effect=lambda msg: msg.mode):
            self.assertTrue(helpers.set_flight_mode(peer, "MISSION"))
        self.assertEqual(peer.set_mode.call_count, 2)
        accepted = mav_message("COMMAND_ACK", command=176, result=0)
        self.assertFalse(helpers.set_flight_mode(Peer(self.clock, [accepted]), "MISSION"))
        denied = Peer(self.clock, [mav_message("COMMAND_ACK", command=176, result=2)])
        self.assertFalse(helpers.set_flight_mode(denied, "MISSION"))
        self.assertEqual(denied.set_mode.call_count, 1)

    def test_target_upload_does_not_set_current_and_return_does(self):
        peer = Mock()
        with patch.object(helpers, "set_flight_mode", return_value=True) as mode, \
                patch.object(helpers, "upload_mission", return_value=True) as upload, \
                patch.object(helpers, "set_current_items", return_value=True) as current:
            self.assertTrue(helpers.hold_and_upload(peer, self.items))
            mode.assert_called_once_with(peer, "HOLD")
            upload.assert_called_once_with(peer, self.items)
            current.assert_not_called()
            self.assertTrue(helpers.resume_return(peer, 2))
            current.assert_called_once_with(peer, 2)
            self.assertEqual(mode.call_args.args, (peer, "MISSION"))


class ControlledPool:
    def __init__(self):
        self.calls = []

    def submit(self, operation, *args):
        future = Future()
        self.calls.append((operation, args, future))
        return future


class NodeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.clock = Clock()
        for module in (mission, payload):
            p = patch.object(module, "time", self.clock)
            p.start()
            self.addCleanup(p.stop)
        self.peer = Mock()
        self.peer.recv_match.return_value = None
        with patch.object(mission, "connect_px4", return_value=self.peer), \
                patch.object(mission, "get_package_share_directory", return_value="/unused"), \
                patch.object(mission, "load_route", return_value=ROUTE), \
                patch.object(mission.MissionNode, "get_logger", return_value=Mock()):
            self.node = mission.MissionNode()
        self.addCleanup(self.node.destroy_node)
        self.node.route_upload_pool.shutdown()
        self.node.route_upload_pool = ControlledPool()
        self.node.mission_pub = Mock()
        self.node.status_pub = Mock()
        self.node.enable_sitl_commands = True
        self.node.target_in_approved_area = Mock(return_value=True)
        self.payload = payload.PayloadNode()
        self.addCleanup(self.payload.destroy_node)
        self.payload.mission_pub = Mock()
        self.payload.status_pub = Mock()
        self.payload.target_in_approved_area = Mock(return_value=True)

    def telem(self, **overrides):
        data = dict(stale=False, mission_seq=0, mission_total=4, mode="MISSION", armed=True,
                    position_age_s=0.0, mission_age_s=0.0, heartbeat_age_s=0.0, landed_age_s=0.0,
                    mission_rx_monotonic_s=self.clock.now, landed_state=2,
                    lat=TARGET["lat"], lon=TARGET["lon"], alt_m=5.0,
                    vx_mps=0.0, vy_mps=0.0, vz_mps=0.0)
        data.update(overrides)
        return data

    def event(self, publisher):
        return json.loads(publisher.publish.call_args.args[0].data)

    def finish_job(self, result=True):
        self.node.route_upload_job[0].set_result(result)
        self.node.status_tick()

    def ready_for_target(self):
        n = self.node
        n.state = "ROUTE_FLYING"
        n.current_mission_kind = "A"
        n.expected_total = 6
        n.wait_seq = 4
        telem = self.telem(mission_seq=4, mission_total=6, **ROUTE["wait"])
        for _ in range(5):
            n.telemetry_callback(message(**telem))
            self.clock.now += 0.5
        self.assertEqual(n.state, "WAITING_TARGET")

    def request_target(self):
        self.ready_for_target()
        self.node.start_target_mission(7, TARGET)
        self.assertEqual(self.node.state, "UPDATING_MISSION")

    def request_payload(self):
        self.payload.status_callback(message(node="mission_node", state="WAITING_TARGET"))
        self.payload.targets_callback(message(target_id=7, **TARGET))
        self.assertEqual(self.payload.state, "REQUESTING")

    def test_pending_job_never_drains_worker_connection(self):
        self.node.state = "UPLOADING_ROUTE"
        self.node.submit_job("upload_route", helpers.upload_mission, self.peer, [], items=[])
        self.node.status_tick()
        self.peer.recv_match.assert_not_called()
        self.node.status_pub.publish.assert_called()

    def test_initial_upload_requires_fresh_matching_telemetry(self):
        self.node.telemetry_callback(message(**self.telem(armed=False, landed_state=1)))
        with patch.object(mission, "load_route", return_value=ROUTE):
            self.node.mission_callback(message(action="prepare_route"))
        self.assertEqual(self.node.state, "UPLOADING_ROUTE")
        self.assertIs(self.node.route_upload_pool.calls[-1][0], helpers.upload_initial_mission)
        self.finish_job()
        for total, stamp in [(7, 100.0), (6, 99.0)]:
            self.node.telemetry_callback(message(**self.telem(mission_total=total, mission_rx_monotonic_s=stamp)))
            self.assertEqual(self.node.state, "VERIFYING_ROUTE")
        self.node.telemetry_callback(message(**self.telem(mission_total=6, mission_seq=4)))
        self.assertEqual(self.node.state, "VERIFYING_ROUTE")
        self.node.telemetry_callback(message(**self.telem(mission_total=6)))
        self.assertEqual(self.node.state, "ROUTE_READY")

    def test_initial_upload_requires_fresh_disarmed_on_ground_state(self):
        for overrides in ({"armed": True, "landed_state": 1},
                          {"armed": False, "landed_state": 2},
                          {"armed": False, "landed_state": 1, "heartbeat_age_s": 4.0},
                          {"armed": False, "landed_state": 1, "landed_age_s": 4.0}):
            self.node.telemetry_callback(message(**self.telem(**overrides)))
            self.node.mission_callback(message(action="prepare_route"))
            self.assertEqual(self.node.state, "IDLE")
            self.assertIsNone(self.node.route_upload_job)

    def test_full_target_return_and_landing_flow(self):
        self.request_target()
        n = self.node
        self.assertEqual(self.event(n.mission_pub)["action"], "target_accepted")
        self.assertEqual(n.route_upload_job[1], "upload_target")
        # Old telemetry while uploading must not abort the operation.
        n.telemetry_callback(message(**self.telem(mission_total=6)))
        self.assertEqual(n.state, "UPDATING_MISSION")
        n.start_target_mission(7, TARGET)
        self.assertEqual(len(n.route_upload_pool.calls), 1)
        self.finish_job()
        for total, seq, stamp in [(6, 4, self.clock.now), (4, 0, 99.0), (4, 1, self.clock.now)]:
            n.telemetry_callback(message(**self.telem(mission_total=total, mission_seq=seq,
                                                       mission_rx_monotonic_s=stamp)))
            self.assertEqual(n.state, "VERIFYING_TARGET")
        n.telemetry_callback(message(**self.telem()))
        self.assertEqual(n.state, "STARTING_TARGET")
        self.finish_job()
        self.assertEqual(n.state, "TARGET_FLYING")
        self.assertEqual(self.event(n.mission_pub)["action"], "target_started")
        # A delayed pre-upload telemetry message is ignored after verification too.
        n.telemetry_callback(message(**self.telem(mission_total=6, mission_rx_monotonic_s=99.0)))
        self.assertEqual(n.state, "TARGET_FLYING")
        for _ in range(5):
            n.telemetry_callback(message(**self.telem(mission_seq=1)))
            self.clock.now += 0.5
        self.assertEqual(n.state, "HOLDING_TARGET")
        n.mission_callback(message(action="drop_complete", target_id=8))
        self.assertEqual(n.state, "HOLDING_TARGET")
        n.mission_callback(message(action="drop_complete", target_id=7))
        self.assertEqual(n.state, "STARTING_RETURN")
        self.assertEqual(n.route_upload_pool.calls[-1][:2], (helpers.resume_return, (self.peer, 2)))
        self.finish_job()
        self.assertEqual(n.state, "RETURNING")
        n.telemetry_callback(message(**self.telem(mission_seq=3)))
        self.assertEqual(n.state, "LANDING")
        n.telemetry_callback(message(**self.telem(mission_seq=3, armed=False, landed_state=1)))
        self.assertEqual(n.state, "COMPLETE")

    def test_worker_exception_requests_hold_and_only_confirms_after_success(self):
        self.request_target()
        self.node.route_upload_job[0].set_exception(RuntimeError("lost link"))
        self.node.status_tick()
        self.assertEqual(self.node.state, "HOLDING_ERROR")
        self.assertEqual(self.node.route_upload_job[1], "error_hold")
        self.assertEqual(self.event(self.node.mission_pub)["action"], "target_failed")
        self.finish_job()
        self.assertEqual(self.node.state, "ERROR_HOLD")

    def test_verification_timeout_failed_hold_and_ground_reset(self):
        n = self.node
        n.handle_route_upload_result(True, [0] * 6, "upload_route")
        self.clock.now += 5.0
        n.status_tick()
        self.assertEqual(n.state, "HOLDING_ERROR")
        self.finish_job(False)
        self.assertEqual(n.state, "ERROR")
        n.telemetry_callback(message(**self.telem()))
        n.mission_callback(message(action="reset_error"))
        self.assertEqual(n.state, "ERROR")
        n.telemetry_callback(message(**self.telem(armed=False, landed_state=1)))
        n.mission_callback(message(action="reset_error"))
        self.assertEqual(n.state, "IDLE")
        self.assertIsNone(n.expected_total)

    def test_target_rejection_reports_reason_and_does_not_consume_id(self):
        self.ready_for_target()
        self.node.enable_sitl_commands = False
        self.node.start_target_mission(7, TARGET)
        self.assertEqual(self.event(self.node.mission_pub)["action"], "target_rejected")
        self.assertNotIn(7, self.node.processed_targets)
        self.assertIsNone(self.node.route_upload_job)

    def test_both_nodes_use_configured_target_bounds(self):
        del self.node.target_in_approved_area
        del self.payload.target_in_approved_area
        for node in (self.node, self.payload):
            self.assertFalse(node.target_in_approved_area(TARGET))
            node.target_area_bounds = (47.0, 47.0001, 8.0, 8.0001)
            self.assertTrue(node.target_in_approved_area(TARGET))
            self.assertFalse(node.target_in_approved_area({"lat": 48.0, "lon": 8.0}))
        self.request_payload()
        self.request_target()

    def test_payload_rejection_returns_idle_and_can_retry(self):
        self.request_payload()
        self.assertNotIn(7, self.payload.processed_targets)
        self.payload.mission_callback(message(action="target_rejected", target_id=7, reason="Not stable"))
        self.assertEqual(self.payload.state, "IDLE")
        self.payload.targets_callback(message(target_id=7, **TARGET))
        self.assertEqual(self.payload.state, "REQUESTING")

    def test_payload_status_recovers_lost_events_and_drop_is_one_shot(self):
        self.request_payload()
        p = self.payload
        for state, expected in [("UPDATING_MISSION", "ACCEPTED"), ("TARGET_FLYING", "FLYING"),
                                ("HOLDING_TARGET", "SIMULATED_DROP")]:
            p.status_callback(message(node="mission_node", state=state, target_id=7))
            self.assertEqual(p.state, expected)
        timer = p.drop_timer
        p.mission_callback(message(action="target_reached", target_id=7))
        self.assertIs(p.drop_timer, timer)
        p.finish_drop()
        self.assertEqual(p.state, "DONE")
        self.assertEqual(self.event(p.mission_pub)["action"], "drop_complete")
        count = p.mission_pub.publish.call_count
        p.finish_drop()
        self.assertEqual(p.mission_pub.publish.call_count, count)

    def test_payload_timeout_does_not_retry_uncertain_request(self):
        self.request_payload()
        self.clock.now += 5.0
        self.payload.status_callback(message(node="mission_node", state="WAITING_TARGET"))
        self.payload.check_request()
        self.assertEqual(self.payload.state, "FAILED")
        self.payload.targets_callback(message(target_id=7, **TARGET))
        self.assertEqual(self.payload.mission_pub.publish.call_count, 1)

    def test_payload_failure_cancels_drop_and_stale_status_blocks_completion(self):
        self.request_payload()
        p = self.payload
        p.status_callback(message(node="mission_node", state="HOLDING_TARGET", target_id=7))
        p.mission_callback(message(action="target_failed", target_id=7))
        self.assertIsNone(p.drop_timer)
        p.finish_drop()
        self.assertEqual(p.state, "FAILED")
        self.assertEqual(p.mission_pub.publish.call_count, 1)
        p.status_callback(message(node="mission_node", state="IDLE", target_id=None))
        self.assertEqual(p.state, "IDLE")
        p.current_target_id = 8
        p.state = "FLYING"
        p.status_callback(message(node="mission_node", state="HOLDING_TARGET", target_id=8))
        self.clock.now += 4.0
        p.finish_drop()
        self.assertEqual(p.state, "FAILED")
        self.assertIsNone(p.drop_timer)


if __name__ == "__main__":
    unittest.main()
