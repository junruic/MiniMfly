# MiniMfly
Small scale flight system code developed for Adele. Test only with quadcopter mode. 

## SITL preparation

- Fill `src/mair_demo/config/route.json` with the intended simulation route. The
  checked-in null values intentionally fail validation.
- Set the same `target_area_bounds` ROS parameter on `mission_node` and
  `payload_node`: `[min_lat, max_lat, min_lon, max_lon]`. The default zero-sized
  rectangle rejects all targets. Bounds must be finite, ordered coordinates;
  the rectangle includes its edges. This checks target coordinates, not the
  whole flight path, and does not replace the PX4 geofence.
- Mission commands use UDP 14540; telemetry uses a separate UDP 14553 endpoint.
  Configure a PX4 output/forwarder to 14553, or override the telemetry node's
  `connection_string` with its actual dedicated output endpoint.
- Enable the target-mission path with `--ros-args -p enable_sitl_commands:=true`
  when starting `mission_node`. The default is `false`. This parameter does not
  arm the vehicle or start the initial route; `prepare_route` only uploads it.
- Run mission and telemetry nodes on the same host/clock domain: upload
  verification compares their monotonic timestamps.

Dynamic target handling uploads the full replacement mission with item 0 marked
current, waits for fresh matching telemetry, then requests MISSION mode. Return
uses MISSION_SET_CURRENT and waits for MISSION_CURRENT before resuming MISSION.
MAVLink operations run sequentially in a worker so ROS callbacks remain active.

Preparing mission A requires fresh disarmed/on-ground telemetry. After upload it
explicitly selects item 0 and verifies fresh telemetry with sequence 0 before
ROUTE_READY, because PX4 can preserve progress on identical mission uploads.
Waypoint acceptance radii use `arrival_radius_m` from the route instead of
inheriting PX4's potentially much larger default `NAV_ACC_RAD`.

Payload requests move through REQUESTING, ACCEPTED and FLYING. Rejection returns
to IDLE; an unacknowledged request or stale mission status enters FAILED without
automatically repeating the request. Error handling requests HOLD: ERROR_HOLD
means the mode was confirmed; ERROR means it could not be confirmed. The
`reset_error` action on `/mission` resets mission errors only with fresh telemetry
showing disarmed and on-ground. Inspect the mission state before recovering a
payload-only timeout.

## Regression tests

Run from the repository root in a ROS 2 Humble shell:

```bash
source /opt/ros/humble/setup.bash
export PYTHONPATH="$PWD/src/mair_demo:$PYTHONPATH"
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s src/mair_demo/test -v
```

Tests use real ROS classes with a fake MAVLink peer. They do not contact PX4;
passing these tests does not replace a SITL flight test.
