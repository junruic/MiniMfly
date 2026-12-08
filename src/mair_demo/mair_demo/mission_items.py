import math
import json
from pymavlink import mavutil
import time

def load_route(file_path):
    try:
        with open(file_path, 'r', encoding = "utf-8") as f:
            route = json.load(f)
    except (OSError, ValueError) as e:
        print(f"Failed to load {file_path}: {e}")
        return None

    if not isinstance(route, dict):
        print("Route must be a dictionary")
        return None
    
    required_fields = [
        "home",
        "perimeter",
        "wait",
        "takeoff_alt_m",
        "mission_alt_m",
        "arrival_radius_m",
        "stable_seconds",
    ]

    for field in required_fields:
        if field not in route:
            print(f"Missing required_fields:{field}")
            return None

    perimeter = route["perimeter"]

    if not isinstance(perimeter, list):
        print("Perimeter must be a list")
        return None

    if len(perimeter) < 3:
        print("Insufficient perimeter waypoints")
        return None

    positions = [route["home"], route["wait"]] + perimeter

    for position in positions:
        if not isinstance(position, dict) or "lat" not in position or "lon" not in position:
            print("Mission latitude or longitude")
            return None

        lat = position["lat"]
        lon = position["lon"]

        for value in [lat, lon]:

            if(
                not isinstance(value, (int, float))
                or isinstance(value, bool)
                or not math.isfinite(value)
            ):
                print("Invalid coordinate value")
                return None
        if not -90 <= lat <= 90:
            print("Latitude out of range")
            return None

        if not -180 <= lon <=180:
            print("Longitude out of range")
            return None

    positive_fields = [
        "takeoff_alt_m",
        "mission_alt_m",
        "arrival_radius_m",
        "stable_seconds",

    ]

    for field in positive_fields:
        value = route[field]

        if(
            not isinstance(value, (int, float))
            or isinstance(value, bool)
            or not math.isfinite(value)
            or value <= 0
        ):
            print(f"Invalid value for {field}")
            return None

    # TODO: can consider to add a geofence here, though we already have geofence in qgc
    print("Basic route validation passed")
    return route



def make_item(seq, command, lat, lon, alt, params):
    return {
        "seq": seq,
        "frame": mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
        "command": command,
        "current": 1 if seq == 0 else 0,
        "autocontinue":1,
        "param1": params.get("param1", 0),#key, default value
        "param2": params.get("param2", 0),
        "param3": params.get("param3", 0),
        "param4": params.get("param4", math.nan),
        "x": lat,
        "y": lon,
        "z": alt
    }

'''
if __name__ =="__main__":
    item = make_item(
        seq = 0,
        command = mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
        lat=0.0,
        lon=0.0,
        alt = 5.0,
        params={}
    )
    print(json.dumps(item, indent = 4))
'''

def build_initial_mission(route):
    items = []
    home = route["home"]
    perimeter = route["perimeter"]
    wait = route["wait"]

    takeoff_alt = route["takeoff_alt_m"]
    mission_alt = route["mission_alt_m"]

    items.append(
        make_item(
            seq = 0,
            command = mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            lat = home["lat"],
            lon = home["lon"],
            alt=takeoff_alt,
            params = {}
        )
    )

    for point in perimeter:
        items.append(
            make_item(
                seq = len(items),
                command = mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
                lat = point["lat"],
                lon = point["lon"],
                alt = mission_alt,
                params={"param2": route["arrival_radius_m"], "param4": math.nan}
            )
        )

    items.append(
        make_item(
            seq = len(items),
            command = mavutil.mavlink.MAV_CMD_NAV_LOITER_UNLIM,
            lat = wait["lat"],
            lon = wait["lon"],
            alt = mission_alt,
            params= {}
        )
    )

    wait_seq = len(items) - 1

    items.append(
        make_item(
            seq = len(items),
            command = mavutil.mavlink.MAV_CMD_NAV_LAND,
            lat = home["lat"],
            lon = home["lon"],
            alt = 0.0,
            params = {}
        )
    )

    land_seq = len(items) - 1

    for index, item in enumerate(items):
        if item["seq"] != index:
            raise ValueError("Invalid mission sequence")

    return items, wait_seq, land_seq


def build_target_mission(route, target):
    if not isinstance(target, dict):
        raise ValueError("Invalid target object")
    if "lat" not in target or "lon" not in target:
        raise ValueError("Missing target coordinates")

    lat = target["lat"]
    lon = target["lon"]

    for value in [lat, lon]:
        if(
            not isinstance(value, (int, float))
            or isinstance(value, bool)
            or not math.isfinite(value)
        ):
            raise ValueError("Invalid target coordinate")

    if not -90 <= lat <=90:
        raise ValueError("Latitude out of range")

    if not -180 <= lon <= 180:
        raise ValueError("Longitude out of range")

    items = []
    home = route["home"]
    mission_alt = route["mission_alt_m"]

    items.append(
        make_item(
            seq = 0,
            command = mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
            lat = lat,
            lon = lon,
            alt = mission_alt,
            params = {"param2": route["arrival_radius_m"]}
        )
    )
    items.append(
        make_item(
            seq = 1,
            command = mavutil.mavlink.MAV_CMD_NAV_LOITER_UNLIM,
            lat = lat,
            lon = lon,
            alt = mission_alt,
            params = {}
        )
    )

    target_hold_seq = 1

    items.append(
        make_item(
            seq = 2,
            command = mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
            lat = home["lat"],
            lon = home["lon"],
            alt = mission_alt,
            params = {"param2": route["arrival_radius_m"]}
        )
    )
    return_seq = 2

    items.append(
        make_item(
            seq = 3,
            command = mavutil.mavlink.MAV_CMD_NAV_LAND,
            lat = home["lat"],
            lon = home["lon"],
            alt = 0.0,
            params = {}
        )
    )

    land_seq = 3

    return items, target_hold_seq, return_seq, land_seq
            



'''
if __name__ == "__main__":

    route = {
   "home": {
        "lat": 0.0,
        "lon": 0.0
    },
    "perimeter": [
        {
            "lat": 0.0001,
            "lon": 0.0
        },
        {
            "lat": 0.0001,
            "lon": 0.0001
        },
        {
            "lat": 0.0,
            "lon": 0.0001
        },
        {
            "lat": 0.0,
            "lon": 0.00002
        }
    ],
    "wait": {
        "lat": 0.00002,
        "lon": 0.00002
    },
    "takeoff_alt_m": 5.0,
    "mission_alt_m": 5.0,
    }

    items, wait_seq, land_seq = build_initial_mission(route)

    for item in items:
        print(item)

    print("Total itmes:", len(items))
    print("Wait seq:", wait_seq)
    print("Land seq:", land_seq)

    print("\nMission B")
    target = {
        "lat": 0.00005,
        "lon": 0.00005
    }

    items_b, target_hold_seq, return_seq, land_seq = (
        build_target_mission(route, target)
    )

    for item in items_b:
        print(item)
    print("Total items:", len(items_b))
    print("Target hold seq:", target_hold_seq)
    print("Return seq:", return_seq)
    print("Land seq:", land_seq)
'''

