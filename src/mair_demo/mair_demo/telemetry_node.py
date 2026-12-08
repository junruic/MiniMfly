import rclpy
import json
from rclpy.node import Node

from std_msgs.msg import String

from pymavlink import mavutil

from mair_demo.mavlink_helpers import connect_px4

import time

class TelemetryNode(Node):
    def __init__(self):
        super().__init__('telemtry_node')

        self.declare_parameter(
            "connection_string",
            "udpin:127.0.0.1:14553"
        )

        self.declare_parameter("source_system", 201)#declare ros2 parameter so we can change it when starting ros2 nodes e.g. ros2 run mair_demo telemetry_node --ros-args -p publish_interval:=0.2

        self.declare_parameter("publish_interval", 0.1)

        connection_string = self.get_parameter(
            "connection_string"
        ).value

        source_system = self.get_parameter(
            "source_system"
        ).value

        publish_interval = self.get_parameter(
            "publish_interval"
        ).value

        self.master = connect_px4(
            connection_string = connection_string,
            source_system = source_system,
            timeout = 5
        )

        if self.master is None:
            self.get_logger().error("Failed to connect to PX4")

        self.publisher = self.create_publisher(
            String,
            'telem',
            10
        )

        self.recent={}

        self.last_warning_time = None
        self.timer = self.create_timer(publish_interval, self.timer_callback)
        self.position_time = None
        self.mission_time = None
        self.heartbeat_time = None
        self.landed_time = None



    def timer_callback(self):

        if self.master is None:
            now = time.monotonic()
            if(
                self.last_warning_time is None
                or now - self.last_warning_time >=5
            ):
                self.get_logger().warning("Not connected to PX4")
                self.last_warning_time = now

            return
        deadline = time.monotonic() + 0.01

        while time.monotonic() < deadline:
            msg = self.master.recv_match(
                type=[
                    "GLOBAL_POSITION_INT",
                    "MISSION_CURRENT",
                    "HEARTBEAT",
                    "EXTENDED_SYS_STATE"
                ],
                blocking = False
            )

            if msg is None:
                break
            if msg.get_srcSystem() != self.master.target_system:
                continue

            msg_type = msg.get_type()

            if msg_type =="GLOBAL_POSITION_INT":
                self.recent["lat"] = msg.lat / 1e7
                self.recent["lon"] = msg.lon / 1e7

                self.recent["alt_m"] = msg.relative_alt /1e3

                self.recent["vx_mps"] = msg.vx / 100
                self.recent["vy_mps"] = msg.vy / 100
                self.recent["vz_mps"] = msg.vz / 100

                self.position_time = time.monotonic()

            elif msg_type == "MISSION_CURRENT":
                self.recent["mission_seq"] = msg.seq

                if hasattr(msg, "total"):
                    self.recent["mission_total"] = msg.total

                if hasattr(msg, "mission_state"):
                    self.recent["mission_state"] = msg.mission_state

                self.mission_time = time.monotonic()

            elif msg_type == "HEARTBEAT":
                if msg.get_srcComponent() != self.master.target_component:
                    continue

                self.recent["mode"] = self.master.flightmode

                self.heartbeat_time = time.monotonic()

                self.recent["armed"] = bool(
                    msg.base_mode
                    & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                )
            elif msg_type == "EXTENDED_SYS_STATE":
                if msg.get_srcComponent() != self.master.target_component:
                    continue
                self.recent["landed_state"] = msg.landed_state

                self.landed_time = time.monotonic()

        now = time.monotonic()

        position_age = (
            now - self.position_time
            if self.position_time is not None
            else None
        )

        mission_age = (
            now - self.mission_time
            if self.mission_time is not None
            else None
        )

        heartbeat_age = (
            now - self.heartbeat_time
            if self.heartbeat_time is not None
            else None
        )

        landed_age = (
            now - self.landed_time
            if self.landed_time is not None
            else None
        )

        stale = position_age is None or position_age > 1.0


        data = self.recent.copy()

        data["position_age_s"] = position_age
        data["mission_age_s"] = mission_age
        data["mission_rx_monotonic_s"] = self.mission_time
        data["heartbeat_age_s"] = heartbeat_age
        data["landed_age_s"] = landed_age

        data["stale"] = stale

        msg = String()

        msg.data = json.dumps(data)

        self.publisher.publish(msg)

def main(args = None):
    rclpy.init(args = args)

    node = TelemetryNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        if node.master is not None:
            node.master.close()
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()

        
        









