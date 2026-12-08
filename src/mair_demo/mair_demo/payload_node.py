import math
import time
import json

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class PayloadNode(Node):
    def __init__(self):
        super().__init__("payload_node")

        self.state = "IDLE"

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

        self.current_target_id = None
        self.current_target = None

        self.processed_targets = set()

        self.drop_timer = None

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

        self.processed_targets.add(target_id)

        self.state = "FLYING"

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
        #TODO: approved area validation
        return False


    def mission_callback(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return

        if not isinstance(data, dict):
            return

        action = data.get("action")

        if(
            action == "target_rejected"
            and self.state == "FLYING"
            and data.get("target_id") == self.current_target_id
        ):
            self.state = "FAILED"
            self.publish_status("Target rejected")
            return

        if(
            action =="target_reached"
            and self.state =="FLYING"
            and data.get("target_id") == self.current_target_id
        ):
            self.state = "SIMULATED_DROP"

            self.drop_timer = self.create_timer(
                self.drop_wait_seconds,
                self.finish_drop
            )

            self.publish_status("Simulated drop in progress")
    def finish_drop(self):
        if self.state != "SIMULATED_DROP":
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

        self.mission_state_time = time.monotonic()

        if self.state =="FLYING" and self.mission_state == "ERROR":
            self.state = "FAILED"
            self.publish_status("Mission node reported error")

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