from concurrent.futures import ThreadPoolExecutor
import math
import time
import json

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from pymavlink import mavutil

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from mair_demo.target_area import target_in_bounds

from mair_demo.mission_items import(
    load_route,
    build_initial_mission,
    build_target_mission
)

from mair_demo.mavlink_helpers import(
    connect_px4,
    upload_initial_mission,
    set_flight_mode,
    drain_connection,
    hold_and_upload,
    resume_return,
)

def distance_m(lat1, lon1, lat2, lon2):
    """Calculate the horizontal distance in meters between two geographic coordinates using the Haversine formula."""
    R = 6371000

    lat1 = math.radians(lat1)
    lon1 = math.radians(lon1)

    lat2 = math.radians(lat2)
    lon2 = math.radians(lon2)

    dlat = lat2 - lat1
    dlon = lon2 - lon1

    a = (math.sin(dlat /2)**2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon /2)**2)
    
    a = min(1.0, max(0.0, a))

    c = 2 * math.asin(math.sqrt(a))

    return R * c


class MissionNode(Node):
    def __init__(self):
        """
        Initialize the mission node.

        Reads the ROS 2 parameters, loads the route file, connects to PX4 over
        MAVLink, creates the publishers and subscribers, and sets up the
        mission state variables and the 1 Hz status timer.
        """
        super().__init__("mission_node")

        default_route_file = (
            Path(get_package_share_directory("mair_demo"))
            / "config"
            / "route.json"
        )
        self.declare_parameter("route_file", str(default_route_file))
        self.declare_parameter("connection_string", "udpin:127.0.0.1:14540")
        self.declare_parameter("source_system", 200) # System ID of this program (mission_node) on the MAVLink network.
        self.declare_parameter("enable_sitl_commands", False)
        self.declare_parameter("target_area_bounds", [0.0, 0.0, 0.0, 0.0])
        self.target_area_bounds = tuple(self.get_parameter("target_area_bounds").value)

        self.route_file = self.get_parameter("route_file").value
        connection_string = self.get_parameter("connection_string").value
        source_system = self.get_parameter("source_system").value

        self.route = load_route(self.route_file)
        if self.route is None:
            self.get_logger().error("Invalid route configuration")

        # connect to PX4
        self.master = connect_px4(
            connection_string = connection_string,
            source_system = source_system,
            timeout = 5
        )
        if self.master is None:
            self.get_logger().error("Failed to connect to PX4")

        # subscribe and publish topics
        self.telem_sub = self.create_subscription(
            String,
            "/telem",
            self.telemetry_callback,
            10
        )
        self.mission_sub = self.create_subscription(
            String,
            "/mission",
            self.mission_callback,
            10
        )
        self.mission_pub = self.create_publisher(
            String,
            "/mission",
            10
        )
        self.status_pub = self.create_publisher(
            String,
            "/demo_status",
            10
        )

        self.state = "IDLE"                     # current state in state machine
        self.current_mission_kind = None        # mission A: 0 起飞 → 1~4 绕场 → 5 等待点悬停 → 6 降落
                                                # mission B: 0 飞到目标 → 1 目标点悬停 → 2 回家 → 3 降落
        
        self.expected_total = None       
        self.route_ack_time = None       # 任务应有的总步数（A7，B4），和飞控报告的总数对比，不一致就进入 ERROR
        self.mission_time_floor = None
        self.error_detail = ""
        self.wait_seq = None                    # 等待点的编号（A5），判断是否到达等待点
        self.target_hold_seq = None             # 目标点悬停的编号（B1），判断是否到达目标
        self.return_seq = None                  # 回家的编号（B2）
        self.land_seq = None                    # 降落的编号（A6 或 B3），从 RETURNING 切到 LANDING


        self.recent_telem = None                # 最近一条 /telem 数据，start_target_mission 用它再确认飞机稳定在等待点
        self.telem_received_time = None         # 收到那条数据的时间，超过 1 秒就算太旧，不执行目标任务

        self.arrival_since = None               # 从什么时候开始连续满足到达条件，持续够 stable_seconds 才算到达；中途不满足就清空重来
        self.last_arrival_check = None          # 上次满足条件的检查时间，如果间隔超过 1 秒，说明数据断过，重新计时

        self.target_id = None                   # 当前目标的编号，发送 target_reached，并核对 drop_complete 是不是同一个目标
        self.target = None                      # 当前目标的经纬度，判断是否到达目标
        self.processed_targets = set()          # 已接受过的目标编号，拒绝重复目标（因为set可以保证没有重复的元素）

        self.enable_sitl_commands = self.get_parameter("enable_sitl_commands").value

        self.route_upload_pool = ThreadPoolExecutor(max_workers=1) 
        self.route_upload_job = None
        self.status_timer = self.create_timer(1.0, self.status_tick)

    def telemetry_callback(self, msg):
        try:
            telem = json.loads(msg.data)

        except ValueError as e:
            self.get_logger().warning(
                f"Invalid telemetry message: {e}"
            )
            return
        if not isinstance(telem, dict):
            return
        self.recent_telem = telem
        self.telem_received_time = time.monotonic()

        if telem.get("stale") is not False:
            self.arrival_since = None
            self.last_arrival_check = None
            return

        age_limits = {
            "position_age_s": 1.0,
            "mission_age_s": 2.0,
            "heartbeat_age_s":3.0
        }

        for field, limit in age_limits.items():
            age = telem.get(field)

            if(
                not isinstance(age, (int, float))
                or isinstance(age, bool)
                or not math.isfinite(age)
                or not 0<= age <= limit
            ):
                self.arrival_since = None
                self.last_arrival_check = None
                return

        mission_seq = telem.get("mission_seq")
        mission_total = telem.get("mission_total")
        mode = telem.get("mode")

        if type(mission_seq) is not int:
            return

        if self.state in (
            "UPLOADING_ROUTE", "UPDATING_MISSION", "STARTING_TARGET",
            "STARTING_RETURN", "HOLDING_ERROR", "ERROR_HOLD", "ERROR",
        ):
            return

        received_at = telem.get("mission_rx_monotonic_s")
        valid_timestamp = (
            type(received_at) in (int, float) and math.isfinite(received_at)
        )
        if self.state in ("VERIFYING_ROUTE", "VERIFYING_TARGET"):
            if not (
                valid_timestamp and received_at >= self.route_ack_time
                and type(mission_total) is int
                and mission_total == self.expected_total
            ):
                return
            if mission_seq != 0:
                return
            self.mission_time_floor = received_at
            self.route_ack_time = None
            if self.state == "VERIFYING_ROUTE":
                self.transition_to("ROUTE_READY")
            else:
                self.transition_to("STARTING_TARGET")
                self.submit_job("start_target", set_flight_mode, self.master, "MISSION")
            return

        if self.mission_time_floor is not None and (
            not valid_timestamp or received_at < self.mission_time_floor
        ):
            return
        

        if(
            self.expected_total is not None
            and mission_total not in (None, 0)
            and mission_total != self.expected_total
        ):
            self.get_logger().error(
                "Unexpected mission total"
            )

            self.enter_error("Unexpected mission total")
            return

        landed_age = telem.get("landed_age_s")

        landed_fresh = (
            isinstance(landed_age, (int, float))
            and not isinstance(landed_age, bool)
            and 0 <= landed_age <= 3.0
        )

        if self.state =="ROUTE_READY":
            if(
                mode in ("MISSION", "AUTO.MISSION")
                and telem.get("armed") is True
                and landed_fresh
                and telem.get("landed_state") in(
                    mavutil.mavlink.MAV_LANDED_STATE_TAKEOFF,
                    mavutil.mavlink.MAV_LANDED_STATE_IN_AIR
                )
            ):
                self.transition_to("ROUTE_FLYING")
        elif self.state == "ROUTE_FLYING":
            if(
                self.current_mission_kind == "A"
                and self.is_stable_arrival(
                    telem,
                    self.route["wait"],
                    self.wait_seq
                )
            ):
                self.transition_to("WAITING_TARGET")

                self.publish_status("Ready for target")
        elif self.state =="WAITING_TARGET":
            self.is_stable_arrival(
                telem,
                self.route["wait"],
                self.wait_seq
            )
        elif self.state == "TARGET_FLYING":
            if(
                self.current_mission_kind =="B"
                and self.target is not None
                and self.is_stable_arrival(
                    telem,
                    self.target,
                    self.target_hold_seq
                )
            ):
                self.transition_to("HOLDING_TARGET")
                data = {
                    "action": "target_reached",
                    "target_id":self.target_id
                }

                event = String()
                event.data = json.dumps(data)

                self.mission_pub.publish(event)

        elif self.state == "RETURNING":
            if(
                self.current_mission_kind == "B"
                and mission_seq == self.land_seq
            ):
                self.transition_to("LANDING")

        elif self.state =="LANDING":
            if(
                landed_fresh
                and telem.get("landed_state") == mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND
                and telem.get("armed") is False
            ):
                self.transition_to("COMPLETE")

                self.publish_status("Mission completed")


    def mission_callback(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError as e:
            self.get_logger().warning(
                f"Invalid mission message:{e}"
            )
            return 

        if not isinstance(data, dict):
            return 

        action = data.get("action")

        if action == "reset_error":
            telem = self.recent_telem or {}
            fresh = self.telem_received_time is not None and (
                time.monotonic() - self.telem_received_time <= 1.0
            )
            for field in ("heartbeat_age_s", "landed_age_s"):
                age = telem.get(field)
                fresh = fresh and type(age) in (int, float) and 0 <= age <= 3.0
            if (
                self.state in ("ERROR", "ERROR_HOLD")
                and self.route_upload_job is None and fresh
                and telem.get("armed") is False
                and telem.get("landed_state") == mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND
            ):
                self.expected_total = None
                self.current_mission_kind = None
                self.route_ack_time = None
                self.mission_time_floor = None
                self.target_id = None
                self.target = None
                self.error_detail = ""
                self.transition_to("IDLE")
            else:
                self.get_logger().warning("Reset requires fresh disarmed, on-ground telemetry")
            return

        if action == "prepare_route" and self.state =="IDLE":
            telem = self.recent_telem or {}
            fresh = self.telem_received_time is not None and (
                time.monotonic() - self.telem_received_time <= 1.0
            )
            for field in ("heartbeat_age_s", "landed_age_s"):
                age = telem.get(field)
                fresh = fresh and type(age) in (int, float) and 0 <= age <= 3.0
            if not (
                fresh and telem.get("armed") is False
                and telem.get("landed_state") == mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND
            ):
                self.get_logger().warning("prepare_route requires fresh disarmed, on-ground telemetry")
                self.publish_status("Route preparation rejected: confirm fresh disarmed, on-ground telemetry")
                return
            self.route = load_route(self.route_file)

            if self.route is None:
                self.get_logger().error("Invalid route configuration")
                return 

            items, self.wait_seq, self.land_seq = (
                build_initial_mission(self.route)
            )

            if self.master is None:
                self.get_logger().error("PX4 is not connected")
                return
            self.transition_to("UPLOADING_ROUTE")
            self.submit_job(
                "upload_route",
                upload_initial_mission,
                self.master,
                items,
                items = items
            )
        elif action == "target_approach":
            self.start_target_mission(data.get("target_id"), data.get("target"))
        elif(
            action == "drop_complete"
            and self.state == "HOLDING_TARGET"
        ):
            if type(data.get("target_id")) is not int or data["target_id"] != self.target_id:
                self.get_logger().warning("Target ID mismatch")
                return

            self.transition_to("STARTING_RETURN")
            self.submit_job("return", resume_return, self.master, self.return_seq)
        else:
            self.get_logger().debug(
                f"Ignore action {action} in state {self.state}"
            )

    def status_tick(self):
        if self.route_upload_job is not None:
            future, purpose, items = self.route_upload_job
            if future.done():
                self.route_upload_job = None
                try:
                    success = bool(future.result())
                except Exception as exc:
                    self.get_logger().error(f"MAVLink operation failed: {exc}")
                    success = False
                if purpose == "error_hold":
                    self.transition_to("ERROR_HOLD" if success else "ERROR")
                    self.publish_status(self.error_detail)
                elif not success:
                    self.enter_error(f"{purpose} failed")
                elif purpose in ("upload_route", "upload_target"):
                    self.handle_route_upload_result(success, items, purpose)
                elif purpose == "start_target":
                    self.transition_to("TARGET_FLYING")
                    self.publish_event("target_started", self.target_id)
                elif purpose == "return":
                    self.transition_to("RETURNING")

        # The worker is the sole reader during a MAVLink transaction.
        if self.route_upload_job is None:
            try:
                drain_connection(self.master)
            except Exception as exc:
                self.get_logger().warning(f"MAVLink idle receive failed: {exc}")
        if self.state in ("VERIFYING_ROUTE", "VERIFYING_TARGET"):
            if time.monotonic() - self.route_ack_time >= 5.0:
                self.enter_error("Timed out waiting for fresh mission telemetry")
        self.publish_status()
    def publish_status(self, detail = ""):
        data = {
            "node": "mission_node",
            "state": self.state,
            "target_id": self.target_id,
            "detail": detail
        }

        msg = String()
        msg.data = json.dumps(data)

        self.status_pub.publish(msg)

    def transition_to(self, new_state):
        if new_state == self.state:
            return

        old_state = self.state

        self.get_logger().info(
            f"State transition:{old_state} -> {new_state}"
        )

        self.state = new_state
        if new_state =="ERROR":
            self.get_logger().error("Mission node entered ERROR state. Check the actual PX4 mode in QGC")
        if (old_state, new_state) != ("ROUTE_FLYING", "WAITING_TARGET"):
            self.arrival_since = None
            self.last_arrival_check = None

        self.publish_status(
            f"{old_state} -> {new_state}"
        )
    def is_stable_arrival(self, telem, point, expected_seq):
        if self.route is None or telem is None:
            self.arrival_since = None
            return False
        if telem.get("stale") is not False:
            self.arrival_since = None
            return False
        if telem.get("armed") is not True or telem.get("mode") not in ("MISSION", "AUTO.MISSION"):
            self.arrival_since = None
            self.last_arrival_check = None
            return False
        if telem.get("mission_seq") != expected_seq:
            self.arrival_since = None
            return False

        required_fileds = [
            "lat",
            "lon",
            "alt_m",
            "vx_mps",
            "vy_mps",
            "vz_mps",
            "position_age_s",
            "mission_age_s",
            "heartbeat_age_s"
        ]

        for field in required_fileds:
            value = telem.get(field)

            if(
                not isinstance(value, (int, float))
                or isinstance(value, bool)
                or not math.isfinite(value)
            ):
                self.arrival_since = None
                return False

        if not(
            0 <= telem["position_age_s"] <= 1.0
            and 0 <= telem["mission_age_s"] <= 2.0
            and 0 <= telem["heartbeat_age_s"] <= 3.0
        ):
            self.arrival_since = None
            return False

        distance = distance_m(
            telem["lat"],
            telem["lon"],
            point["lat"],
            point["lon"]
        )

        altitude_error = abs(
            telem["alt_m"] - self.route["mission_alt_m"]
        )

        horizontal_speed = math.hypot(
            telem["vx_mps"],
            telem["vy_mps"]
        )

        vertical_speed = abs(telem["vz_mps"])

        arrived = (
            distance <= self.route["arrival_radius_m"]
            and altitude_error <= 0.5
            and horizontal_speed <= 0.5
            and vertical_speed <= 0.3
        )
        now = time.monotonic()

        if not arrived:
            self.arrival_since = None
            self.last_arrival_check = None
            return False

        if(
            self.arrival_since is None
            or self.last_arrival_check is None
            or now - self.last_arrival_check >1.0
        ):
            self.arrival_since = now
        self.last_arrival_check = now

        return (
            now -self.arrival_since >= self.route["stable_seconds"]
        )

    def handle_route_upload_result(self, success, items, purpose):
        if not success:
            self.enter_error(f"{purpose} failed")
            return
        self.expected_total = len(items)
        self.current_mission_kind = "A" if purpose == "upload_route" else "B"
        self.route_ack_time = time.monotonic()
        self.mission_time_floor = None
        self.transition_to("VERIFYING_ROUTE" if purpose == "upload_route" else "VERIFYING_TARGET")

    def start_target_mission(self, target_id, target):
        if type(target_id) is not int:
            self.get_logger().warning("Invalid target ID")
            return
        if target_id == self.target_id and target == self.target and self.state in (
            "UPDATING_MISSION", "VERIFYING_TARGET", "STARTING_TARGET",
            "TARGET_FLYING", "HOLDING_TARGET",
        ):
            self.publish_event("target_accepted", target_id)
            return

        reason = None
        if self.state != "WAITING_TARGET":
            reason = f"Mission is {self.state}"
        elif not self.enable_sitl_commands:
            reason = "SITL commands are disabled"
        elif self.master is None:
            reason = "PX4 is not connected"
        elif target_id in self.processed_targets:
            reason = "Target ID was already accepted"
        elif not isinstance(target, dict):
            reason = "Invalid target"
        elif self.telem_received_time is None or time.monotonic() - self.telem_received_time > 1.0:
            reason = "Telemetry is stale"
        elif not self.is_stable_arrival(self.recent_telem, self.route["wait"], self.wait_seq):
            reason = "Wait position is not stable"
        if reason is not None:
            self.publish_event("target_rejected", target_id, reason=reason)
            return

        try:
            items, hold_seq, return_seq, land_seq = build_target_mission(self.route, target)
        except ValueError as exc:
            self.publish_event("target_rejected", target_id, reason=str(exc))
            return
        if not self.target_in_approved_area(target):
            self.publish_event("target_rejected", target_id, reason="Target area not approved")
            return

        self.target_id = target_id
        self.target = dict(target)
        self.target_hold_seq = hold_seq
        self.return_seq = return_seq
        self.land_seq = land_seq
        self.processed_targets.add(target_id)
        self.transition_to("UPDATING_MISSION")
        self.submit_job("upload_target", hold_and_upload, self.master, items, items=items)
        self.publish_event("target_accepted", target_id)

    def enter_error(self, detail):
        if self.state in ("HOLDING_ERROR", "ERROR_HOLD", "ERROR"):
            return
        self.error_detail = detail
        self.route_ack_time = None
        if self.target_id is not None:
            self.publish_event("target_failed", self.target_id, reason=detail)
        if self.master is None:
            self.transition_to("ERROR")
            return
        self.transition_to("HOLDING_ERROR")
        self.submit_job("error_hold", set_flight_mode, self.master, "HOLD")

    def target_in_approved_area(self, target):
        return target_in_bounds(target, self.target_area_bounds)

    def submit_job(self, purpose, operation, *args, items =None):
        if self.route_upload_job is not None:
            raise RuntimeError("Another job is already in progress")

        future = self.route_upload_pool.submit(operation, *args)
        self.route_upload_job = (future, purpose, items)
    def publish_event(self, action, target_id, **extra):
        data = {
            "action":action,
            "target_id": target_id,
            **extra
        }

        msg = String()
        msg.data = json.dumps(data)
        self.mission_pub.publish(msg)

def main():
    rclpy.init()

    node = MissionNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.route_upload_pool.shutdown(wait=True, cancel_futures=True)
        if node.master is not None:
            node.master.close()

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()
