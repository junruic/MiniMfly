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
    master.close()
    return None




def drain_connection(master):
    if master is None:
        return

    deadline = time.monotonic() + 0.005

    for _ in range(200):
        if time.monotonic() >= deadline:
            break
        if master.recv_match(blocking = False) is None:
            break


def upload_mission(master, items, expected_mission_type = 0, *, retry_initial_count = True):
    if master is None or not items:
        return False


    if not master.mavlink20():
        print("Mission upload requires MAVLink 2.0")
        return False

    if any(item["seq"] != index for index, item in enumerate(items)):
        print("Invalid mission sequence")
        return False
    drain_connection(master)

    deadline = time.monotonic() + 30.0
    sent = set()
    last_seq = None
    last_request_type = "MISSION_REQUEST_INT"
    retries = 0

    def send_last():
        if last_seq is None:
            master.mav.mission_count_send(
                master.target_system,
                master.target_component,
                len(items),
                expected_mission_type
            )
            return
        item = items[last_seq]

        args = (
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
            item["param4"]
        )

        if last_request_type == "MISSION_REQUEST_INT":
            master.mav.mission_item_int_send(
                *args,
                round(item["x"] * 1e7),
                round(item["y"] * 1e7),
                item["z"],
                expected_mission_type
            )
        else:
            master.mav.mission_item_send(
                *args,
                float(item["x"]),
                float(item["y"]),
                item["z"],
                expected_mission_type
            )
    send_last()
    next_retry = time.monotonic() + 2.0

    while time.monotonic() < deadline:
        now = time.monotonic()

        if now >= next_retry:
            retry_limit = (
                2 if last_seq is not None or retry_initial_count else 0
            )
            if retries >= retry_limit:
                print("Mission upload timed out")
                return False
            retries += 1
            send_last()
            next_retry = time.monotonic() + 2.0

        msg = master.recv_match(
            type = [
                "MISSION_REQUEST_INT",
                "MISSION_REQUEST",
                "MISSION_ACK"
            ],
            blocking = True,
            timeout = max(
                0.0,
                min(deadline, next_retry) - time.monotonic()
            ),
        )

        if msg is None:
            continue
        if msg.get_srcSystem() != master.target_system:
            continue
        if msg.get_srcComponent() != master.target_component:
            continue
        if getattr(msg, "mission_type", 0) != expected_mission_type:
            continue
        if msg.target_system not in (0, master.source_system):
            continue

        if msg.target_component not in (0, master.source_component):
            continue

        msg_type = msg.get_type()

        if msg_type =="MISSION_ACK":
            return(
                msg.type == mavutil.mavlink.MAV_MISSION_ACCEPTED
                and len(sent) == len(items)
            )
        seq = msg.seq

        if not 0 <= seq < len(items):
            print(f"Invalid requested sequence:{seq}")
            return False

        if seq not in sent:
            retries = 0

        last_seq = seq
        last_request_type = msg_type

        send_last()
        sent.add(seq)
        next_retry = time.monotonic() + 2.0

    print("Mission upload total timeout")
    return False


def set_current_items(master, seq):
    if master is None or type(seq) is not int or seq < 0:
        return False

    drain_connection(master)

    for _ in range(3):
        master.mav.mission_set_current_send(
            master.target_system,
            master.target_component,
            seq,
        )

        deadline = time.monotonic() + 2.0

        while time.monotonic() < deadline:
            msg = master.recv_match(
                type = "MISSION_CURRENT",
                blocking = True,
                timeout = max(0.0, deadline - time.monotonic())
            )

            if msg is None:
                break
            if(
                msg.get_srcSystem() == master.target_system
                and msg.get_srcComponent() == master.target_component
                and msg.seq == seq
            ):
                return True
    print("Failed to set current mission item")
    return False


def set_flight_mode(master, mode):
    if master is None:
        print("Not connected to PX4")
        return False
    mode = mode.upper()
    if mode == "HOLD":
        mode = "LOITER"
    mode_map = master.mode_mapping()
    if mode_map is None or mode not in mode_map:
        print(f"Unknown flight mode: {mode}")
        return False

    command = mavutil.mavlink.MAV_CMD_DO_SET_MODE
    drain_connection(master)
    # PX4 can temporarily reject MISSION just after replacing a mission.
    # Retry the mode handoff only; never upload the mission again here.
    for _ in range(3):
        master.set_mode(mode)
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            msg = master.recv_match(
                type=["COMMAND_ACK", "HEARTBEAT"],
                blocking=True,
                timeout=max(0.0, deadline - time.monotonic()),
            )
            if msg is None:
                break
            if (msg.get_srcSystem() != master.target_system
                    or msg.get_srcComponent() != master.target_component):
                continue
            if msg.get_type() == "COMMAND_ACK":
                if msg.command != command:
                    continue
                if (getattr(msg, "target_system", 0) not in (0, master.source_system)
                        or getattr(msg, "target_component", 0) not in (0, master.source_component)):
                    continue
                if msg.result == mavutil.mavlink.MAV_RESULT_TEMPORARILY_REJECTED:
                    # Keep receiving until this attempt's deadline before retrying.
                    continue
                if msg.result not in (
                    mavutil.mavlink.MAV_RESULT_ACCEPTED,
                    mavutil.mavlink.MAV_RESULT_IN_PROGRESS,
                ):
                    print(f"Flight mode rejected: {msg.result}")
                    return False
            elif mavutil.mode_string_v10(msg) == mode:
                # The resulting mode, not just acceptance of the command, is required.
                print(f"Flight mode confirmed: {mode}")
                return True
    print(f"Failed to confirm flight mode: {mode}")
    return False

def upload_initial_mission(master, items):
    # PX4 may keep the old sequence when an identical mission is uploaded again.
    # Called only during disarmed, on-ground preparation of mission A.
    return upload_mission(master, items) and set_current_items(master, 0)


def hold_and_upload(master, items):
    if not set_flight_mode(master, "HOLD"):
        return False
    return upload_mission(master, items)

def resume_return(master,seq):
    if not set_flight_mode(master, "HOLD"):
        return False
    if not set_current_items(master, seq):
        return False
    return set_flight_mode(master, "MISSION")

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
