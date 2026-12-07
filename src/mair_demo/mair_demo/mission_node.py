import math
import time
import json

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from pymavlink import mavutil

from mission_items import(
    load_route,
    build_initial_mission,
    build_target_mission
)

from mavlink_helpers import(
    connect_px4,
    upload_mission,
    set_current_item,
    set_flight_mode
)

def distance_m(lat1, lon1, lat2, lon2):
    R = 6371000

    lat1 = math.radians(lat1)
    lon1 = math.radians(lon1)

    lat2 = math.radians(lat2)
    lon2 = math.radians(lon2)

    dlat = lat2 - lat1
    dlon = lon2 - lon1

    a = (
        math.sin(dlat /2)**2
        +math.cos(lat1)*math.cos(lat2)
        *math.sin(dlon /2) **2
    )

    a = min(1.0, max(0.0, a))

    c = 2*math.asin(math.sqrt(a))

    return R * c







class MissionNode(Node):
    def __init__(self):
        super().__init__("mission_node")

        self.declare_parameter("route_file", "route.json")

        self.declare_parameter("connection_string", "udpin:127.0.0.1:14551")

        self.declare_parameter("source_system", 200)

        self.route_file = self.get_parameter(
            "route_file"
        ).value

        connection_string = self.get_parameter(
            "connection_string"
        ).value

        source_system = self.get_parameter(
            "source_system"
        ).value

        self.state = "IDLE"

        self.current_mission_kind = None

        self.route = load_route(self.route_file)

        if self.route is None:
            self.get_logger().error("Invalid route configuration")

        self.master = connect_px4(
            connection_string = connection_string,
            source_system = source_system,
            timeout = 5
        )

        if self.master is None:
            self.get_logger().error("Failed to connect to PX4")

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

        self.recent_telem = None

        self.expected_total = None

        self.wait_seq = None
        self.target_hold_seq = None
        self.return_seq = None
        self.land_seq = None

        self.arrival_since = None
        self.last_arrival_check = None

        self.target_id = None
        self.target = None

        self.landed_time = None
        self.telem_received_time = None

        self.processed_targets = set()

        self.enable_sitl_commands = False

        self.status_timer = self.create_timer(
            1.0,
            self.publish_status
        )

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
        if(
            self.expected_total is not None
            and mission_total not in (None, 0)
            and mission_total != self.expected_total
        ):
            self.get_logger().error(
                "Unexpected mission total"
            )

            self.transition_to("ERROR_HOLD")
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

        if action == "prepare_route" and self.state =="IDLE":
            self.route = load_route(self.route_file)

            if self.route is None:
                self.get_logger().error("Invalid route configuration")
                return 

            items, self.wait_seq, self.land_seq = (
                build_initial_mission(self.route)
            )

            self.get_logger().info(
                f"Generated {len(items)} mission items"
            )

        elif(
            action =="target_approach"
            and self.state =="WAITING_TARGET"
        ):
            target_id = data.get("target_id")
            target = data.get("target")

            if type(target_id) is not int:
                self.get_logger().warning("Invalid target ID")
                return

            if target_id in self.processed_targets:
                self.get_logger().warning("Duplicate target")
                return
            if not isinstance(target, dict):
                self.get_logger().warning("Invalid target")
                return
            self.start_target_mission(
                target_id,
                target
            )
        elif(
            action == "drop_complete"
            and self.state == "HOLDING_TARGET"
        ):
            if data.get("target_id") != self.target_id:
                self.get_logger().warning("Target ID mismatch")
                return

            self.get_logger().info(
                "Simulated drop complete"
            )
        else:
            self.get_logger().debug(
                f"Ignore action {action} in state {self.state}"
            )



    def publish_status(self, detail = ""):
        data = {
            "node": "mission_node",
            "state": self.state,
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

    def handle_route_upload_result(self, success, items):
        if self.state != "IDLE":
            return
        if success:
            self.expected_total = len(items)
            self.current_mission_kind = "A"

            self.transition_to("ROUTE_READY")

            self.publish_status(
                "Mission A ready. Verify mission in QGC"
            )

        else:
            self.transition_to("ERROR_HOLD")

    def start_target_mission(self, target_id, target):
        if not self.enable_sitl_commands:
            return

        if self.state != "WAITING_TARGET":
            return
        if self.telem_received_time is None:
            return

        if time.monotonic() - self.telem_received_time > 1.0:
            return

        if not self.is_stable_arrival(
            self.recent_telem,
            self.route["wait"],
            self.wait_seq
        ):
            self.get_logger().warning("Wait position is not stable")
            return

        if not self.target_in_approved_area(target):
            self.get_logger().warning("Target are not approved")
            return

        self.transition_to("UPDATING_MISSION")

        if not set_flight_mode(self.master, "HOLD"):
            self.transition_to("ERROR_HOLD")
            return

        try:(
            items,
            self.target_hold_seq,
            self.return_seq,
            self.land_seq
        ) = build_target_mission(
            self.route,
            target
        )

        except ValueError as e:
            self.get_logger().error(str(e))
            self.transition_to("ERROR_HOLD")
            return

        if not upload_mission(self.master, items):
            self.transition_to("ERROR_HOLD")
            return

        self.expected_total = len(items)
        self.current_mission_kind = "B"

        if not set_current_item(self.master, 0):
            self.transition_to("ERROR_HOLD")
            return
        if not set_flight_mode(self.master, "MISSION"):
            self.transition_to("ERROR_HOLD")
            return

        self.target_id = target_id
        self.target = target

        self.processed_targets.add(target_id)

        self.transition_to("TARGET_FLYING")

    def target_in_approved_area(self, target):
        #TODO: validate for MAir
        return False

def main():
    rclpy.init()

    node = MissionNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.master is not None:
            node.master.close()

        node.destroy_ndoe()

        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()