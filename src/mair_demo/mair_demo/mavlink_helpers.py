from pymavlink import mavutil
import time

def connect_px4(connection_string, source_system, timeout):
    try:
        master = mavutil.mavlink_connection(
            connection_string,
            source_system = source_system
        )
    except Exception as e:
        print(f"Connection failed:{connection_string}:{e}")
        return None

    deadline = time.monotonic()+timeout
    while time.monotonic() < deadline:
        remaining = deadline - time.monotonic()

        if remaining <= 0:
            break

        hb = master.recv_match(
            type = "HEARTBEAT",
            timeout = remaining,
            blocking = True,
        )

        if hb is None or hb.autopilot != mavutil.mavlink.MAV_AUTOPILOT_PX4:
            continue
        master.target_system = hb.get_srcSystem()
        master.target_component = hb.get_srcComponent()
        print(f"PX4 heartbeat received from system={master.target_system}, compoenet{master.target_component}")

        return master
    print("No PX4 heartbeat received. Check connection and ports.")
    return None





def upload_mission(master, items, expected_mission_type = 0, *, retry_initial_count = False):
    if master is None or len(items) == 0:
        print("Not connect to PX4 or mission is empty")
        return False
    total_timeout = 30
    step_timeout = 2

    if not master.mavlink20():
        print("Mission upload requires MAVLink 2.0")
        return False

    
    deadline = time.monotonic() + total_timeout

    sent = set()

    count_retries = 2 if retry_initial_count else 0
    def send_count():
        master.mav.mission_count_send(
            master.target_system,
            master.target_component,
            len(items),
            expected_mission_type
        )

    send_count()


    while time.monotonic() < deadline:
        remaining = deadline - time.monotonic()

        if remaining <= 0:
            break
        msg = master.recv_match(
            type = [
                "MISSION_REQUEST_INT",
                "MISSION_REQUEST",
                "MISSION_ACK"
            ],
            blocking = True,
            timeout = min(step_timeout, remaining)
        )

        if msg is None:
            if not sent and count_retries > 0 and time.monotonic() < deadline:
                count_retries -= 1
                send_count()
                continue
            print("Mission upload timed out")
            return False

        msg_type = msg.get_type()

        print(f"Received:{msg_type}")

        if msg.get_srcSystem() != master.target_system:
            continue

        if msg.get_srcComponent() != master.target_component:
            continue

        if msg.mission_type != expected_mission_type:
            continue

        if msg.target_system != master.source_system:
            continue

        if msg.target_component != master.source_component:
            continue

        if msg_type in ["MISSION_REQUEST_INT", "MISSION_REQUEST"]:
            seq = msg.seq

            if not 0<= seq < len(items):
                print(f"Invalid requested sequence:{seq}")
                return False
            item = items[seq]
            x = int(item["x"] * 1e7)
            y = int(item["y"] * 1e7)

            master.mav.mission_item_int_send(
                master.target_system,
                master.target_component,
                item["seq"],
                item["frame"],
                item["command"],
                item["current"],
                item["autocontinue"],
                item["param1"],
                item["param2"],
                item["param3"],
                item["param4"],
                x,
                y,
                item["z"],
                expected_mission_type
            )

            sent.add(seq)



            print(
                f"Sent mission item{seq},"
                f"progress:{len(sent)}/{len(items)}"
            )

        elif msg_type =="MISSION_ACK":
            if msg.type !=mavutil.mavlink.MAV_MISSION_ACCEPTED:
                print(f"Mission rejected: {msg.type}")
                return False
            if len(sent) != len(items):
                print("Mission ACK received before all items were sent")
                return False

            print("Mission upload successful")
            return True
        
    print("Mission upload total timeout")
    return False






def set_current_items(master, seq):
    if master is None:
        print("Not connected to PX4")
        return False

    command = mavutil.mavlink.MAV_CMD_DO_SET_MISSION_CURRENT

    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        command,
        0,
        seq,
        0,
        float("nan"),
        float("nan"),
        float("nan"),
        float("nan"),
        float("nan")
    )

    deadline = time.monotonic() + 5

    ack_received = False
    current_seq = None

    while time.monotonic() < deadline:
        remaining = deadline - time.monotonic()

        if remaining <= 0:
            break

        msg = master.recv_match(
            type = [
                "COMMAND_ACK",
                "MISSION_CURRENT"
            ],
            blocking = True,
            timeout =remaining
        )

        if msg is None:
            break
        if msg.get_srcSystem() !=master.target_system:
            continue
        if msg.get_srcComponent() != master.target_component:
            continue

        msg_type = msg.get_type()

        if msg_type == "COMMAND_ACK":
            if msg.command != command:
                continue
            if msg.result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
                print(f"Set current item rejected:{msg.result}")
                return False
            ack_received = True

            print("Set current item command accepted")

        elif msg_type == "MISSION_CURRENT":
            current_seq = msg.seq
        if ack_received and current_seq ==seq:
            print(f"Mission current item set to {seq}")
            return True

    print("Failed to confirm current mission item")
    return False

def set_flight_mode(master, mode):
    if master is None:
        print("Not connected to PX4")
        return False

    mode = mode.upper()

    if mode =="HOLD":
        mode = "LOITER"

    mode_map = master.mode_mapping()

    if mode_map is None or mode not in mode_map:
        print(f"Unknow flight mode:{mode}")
        return False
    command = mavutil.mavlink.MAV_CMD_DO_SET_MODE

    master.set_mode(mode)


    deadline = time.monotonic() + 5

    ack_received = False
    current_mode = None

    while time.monotonic() < deadline:
        remaining = deadline - time.monotonic()

        if remaining <= 0:
            break
        msg = master.recv_match(
            type = [
                "COMMAND_ACK",
                "HEARTBEAT"
            ],
            blocking = True,
            timeout = remaining
        )

        if msg is None:
            break
        if msg.get_srcSystem()!= master.target_system:
            continue
        if msg.get_srcComponent() != master.target_component:
            continue
        msg_type = msg.get_type()

        if msg_type == "COMMAND_ACK":
            if msg.command != command:
                continue
            if msg.result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
                print(f"Flight mode rejected:{msg.result}")
                return False
            ack_received = True
        elif msg_type == "HEARTBEAT":
            current_mode = mavutil.mode_string_v10(msg)

        if ack_received and current_mode == mode:
            print(f"Flight mode changed to {mode}")
            return True
    print(f"Falied to confirm flight mode:{mode}")
    return False


'''
if __name__ == "__main__":
    master = connect_px4(
        connection_string = "udpin:127.0.0.1:14551",
        source_system = 200,
        timeout = 5
    )

    if master is None:
        print("Connection failed")
    else:
        print("Connection successful")
        master.close()
'''