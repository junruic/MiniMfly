import math
import time
import json

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from mair_demo.target_area import target_in_bounds


class PayloadNode(Node):
    def __init__(self):
        super().__init__("payload_node")

        self.state = "IDLE"
        self.declare_parameter("target_area_bounds", [0.0, 0.0, 0.0, 0.0])
        self.target_area_bounds = tuple(self.get_parameter("target_area_bounds").value)

        self.declare_parameter(
            "drop_wait_seconds", 5.0
        )

        self.drop_wait_seconds = self.get_parameter(
            "drop_wait_seconds"
        ).value

        self.target_sub = self.create_subscription(
            String,
            "/targets",
            self.targets_callback,
            10
        )

        self.mission_sub = self.create_subscription(
            String,
            "/mission",
            self.mission_callback,
            10
        )

        self.status_sub = self.create_subscription(
            String,
            "/demo_status",
            self.status_callback,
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

        self.mission_state = None
        self.mission_state_time = None
        self.mission_target_id = None
        self.request_sent_time = None

        self.current_target_id = None
        self.current_target = None

        self.processed_targets = set()

        self.drop_timer = None
        self.request_timer = self.create_timer(0.5, self.check_request)

    def targets_callback(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return

        if not isinstance(data, dict):
            return

        target_id = data.get("target_id")
        lat = data.get("lat")
        lon = data.get("lon")

        if type(target_id) is not int:
            return
        for value in (lat, lon):
            if(
                not isinstance(value, (int, float))
                or isinstance(value, bool)
                or not math.isfinite(value)
            ):
                return

        if not -90 <= lat <=90:
            return

        if not -180 <= lon <= 180:
            return

        if self.state!= "IDLE":
            return

        if self.mission_state != "WAITING_TARGET":
            return

        if self.mission_state_time is None:
            return

        if time.monotonic() -self.mission_state_time > 3.0:
            return

        if target_id in self.processed_targets:
            return

        target = {
            "lat":lat,
            "lon": lon
        }

        if not self.target_in_approved_area(target):
            self.get_logger().warning("Target area not approved")
            return

        self.current_target_id = target_id

        self.current_target = target

        self.state = "REQUESTING"
        self.request_sent_time = time.monotonic()

        event = {
            "action":"target_approach",
            "target_id": self.current_target_id,
            "target": self.current_target
        }

        msg = String()

        msg.data = json.dumps(event)

        self.mission_pub.publish(msg)

        self.get_logger().info("Target request published")

    def target_in_approved_area(self, target):
        return target_in_bounds(target, self.target_area_bounds)


    def mission_callback(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(data, dict):
            return
        target_id = data.get("target_id")
        if type(target_id) is not int or target_id != self.current_target_id:
            return
        action = data.get("action")
        if action == "target_rejected" and self.state == "REQUESTING":
            self.request_sent_time = None
            self.current_target_id = None
            self.current_target = None
            self.state = "IDLE"
            self.publish_status(data.get("reason", "Target rejected"))
        elif action == "target_accepted":
            self.accept_target()
        elif action == "target_started":
            self.accept_target()
            if self.state == "ACCEPTED":
                self.state = "FLYING"
                self.publish_status("Target mission started")
        elif action == "target_failed" and self.state in (
            "REQUESTING", "ACCEPTED", "FLYING", "SIMULATED_DROP",
        ):
            self.fail_request(data.get("reason", "Target mission failed"))
        elif action == "target_reached":
            self.begin_drop()

    def accept_target(self):
        if self.state == "REQUESTING":
            self.processed_targets.add(self.current_target_id)
            self.request_sent_time = None
            self.state = "ACCEPTED"
            self.publish_status("Target request accepted")

    def begin_drop(self):
        if self.state not in ("REQUESTING", "ACCEPTED", "FLYING"):
            return
        self.accept_target()
        self.state = "SIMULATED_DROP"
        self.drop_timer = self.create_timer(self.drop_wait_seconds, self.finish_drop)
        self.publish_status("Simulated drop in progress")

    def fail_request(self, reason):
        self.request_sent_time = None
        if self.drop_timer is not None:
            self.drop_timer.cancel()
            self.destroy_timer(self.drop_timer)
            self.drop_timer = None
        self.state = "FAILED"
        self.publish_status(reason)

    def check_request(self):
        now = time.monotonic()
        if self.state == "REQUESTING" and self.request_sent_time is not None:
            if now - self.request_sent_time >= 5.0:
                self.fail_request("Target acknowledgement timed out; inspect mission status")
                return
        if self.state in ("REQUESTING", "ACCEPTED", "FLYING", "SIMULATED_DROP"):
            if self.mission_state_time is None or now - self.mission_state_time > 3.0:
                self.fail_request("Mission status timed out")
    def finish_drop(self):
        if self.state != "SIMULATED_DROP":
            return
        if (
            self.mission_state != "HOLDING_TARGET"
            or self.mission_target_id != self.current_target_id
            or self.mission_state_time is None
            or time.monotonic() - self.mission_state_time > 3.0
        ):
            self.fail_request("Cannot confirm mission is holding this target")
            return

        if self.drop_timer is not None:
            self.drop_timer.cancel()

            self.destroy_timer(self.drop_timer)

            self.drop_timer = None

        event = {
            "action": "drop_complete",
            "target_id": self.current_target_id
        }

        msg = String()
        msg.data = json.dumps(event)

        self.mission_pub.publish(msg)

        self.state = "DONE"

        self.publish_status("Simulated drop completed")



    def status_callback(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(data, dict):
            return

        if data.get("node") != "mission_node":
            return

        self.mission_state = data.get("state")
        self.mission_target_id = data.get("target_id")

        self.mission_state_time = time.monotonic()

        if self.state in ("REQUESTING", "ACCEPTED", "FLYING", "SIMULATED_DROP"):
            if self.mission_state in ("HOLDING_ERROR", "ERROR_HOLD", "ERROR"):
                self.fail_request("Mission node reported error")
            elif type(self.mission_target_id) is int and self.mission_target_id == self.current_target_id:
                # Status is also an acknowledgement if the event was lost.
                if self.mission_state in ("UPDATING_MISSION", "VERIFYING_TARGET", "STARTING_TARGET"):
                    self.accept_target()
                elif self.mission_state == "TARGET_FLYING":
                    self.accept_target()
                    if self.state == "ACCEPTED":
                        self.state = "FLYING"
                elif self.mission_state == "HOLDING_TARGET":
                    self.begin_drop()
        elif self.state == "FAILED" and self.mission_state == "IDLE" and self.mission_target_id is None:
            # MissionNode only resets an error after confirming disarmed/on-ground.
            self.current_target_id = None
            self.current_target = None
            self.state = "IDLE"
            self.publish_status("Mission reset; ready for a new request")

    def publish_status(self, detail = ""):
        data = {
            "node": "payload_node",
            "state": self.state,
            "detail": detail
        }

        msg = String()
        msg.data = json.dumps(data)

        self.status_pub.publish(msg)


def main():
    rclpy.init()

    node = PayloadNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()

if __name__ =="__main__":
    main()
