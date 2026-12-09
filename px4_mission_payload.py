"""
Upload and fly a waypoint mission with a payload release, over MAVLink, in PX4 SITL.

Mission: take off -> fly a 40 m square -> release payload at the second corner
(MAV_CMD_DO_SET_ACTUATOR) -> return to launch.

The script:
  1. Uploads the mission with the MAVLink mission protocol
     (MISSION_COUNT -> PX4 requests each item -> MISSION_ITEM_INT -> MISSION_ACK)
  2. Arms and starts it (MAV_CMD_MISSION_START)
  3. Logs every position sample and each waypoint reached until landed
  4. Saves the flight to results/ and plots planned vs flown path to images/

Run PX4 SITL first, then:
    pip install pymavlink matplotlib
    python3 px4_mission_payload.py
"""
import csv
import math
import os
import time

os.environ["MAVLINK20"] = "1"
from pymavlink import mavutil  # noqa: E402

CONNECTION = "udpin:0.0.0.0:14540"
ALT = 15.0            # mission altitude, metres above home
SIDE = 40.0           # square side, metres
PAYLOAD_AT = 2        # release after reaching this corner (1-based)
DROP_HOLD_S = 2.0     # hold at the drop waypoint before releasing (0 = fly through)
DROP_RADIUS_M = 0.5   # acceptance radius at the drop waypoint (others use 2 m)
EARTH_R = 6378137.0
UNUSED_INT = 2**31 - 1   # INT32_MAX: "parameter not used" in MISSION_ITEM_INT x/y

M = mavutil.mavlink


def offset(lat, lon, north_m, east_m):
    """Return lat/lon moved by north/east metres (flat-earth approximation)."""
    dlat = north_m / EARTH_R
    dlon = east_m / (EARTH_R * math.cos(math.radians(lat)))
    return lat + math.degrees(dlat), lon + math.degrees(dlon)


def build_mission(home_lat, home_lon):
    """List of (command, lat, lon, alt, params) items."""
    corners = [(SIDE, 0), (SIDE, SIDE), (0, SIDE), (0, 0)]
    items = [(M.MAV_CMD_NAV_TAKEOFF, home_lat, home_lon, ALT, [0, 0, 0, math.nan])]
    for i, (n, e) in enumerate(corners, start=1):
        lat, lon = offset(home_lat, home_lon, n, e)
        # param1 = hold time (s), param2 = acceptance radius (m)
        if i == PAYLOAD_AT:
            items.append((M.MAV_CMD_NAV_WAYPOINT, lat, lon, ALT, [DROP_HOLD_S, DROP_RADIUS_M, 0, math.nan]))
        else:
            items.append((M.MAV_CMD_NAV_WAYPOINT, lat, lon, ALT, [0, 2.0, 0, math.nan]))
        if i == PAYLOAD_AT:
            # Actuator 1 to full: the payload output (pump/servo) on a real vehicle
            items.append((M.MAV_CMD_DO_SET_ACTUATOR, 0, 0, 0, [1.0, math.nan, math.nan, math.nan, math.nan, math.nan, 0]))
        if i == PAYLOAD_AT + 1:
            # ...and back off once the next waypoint is reached
            items.append((M.MAV_CMD_DO_SET_ACTUATOR, 0, 0, 0, [-1.0, math.nan, math.nan, math.nan, math.nan, math.nan, 0]))
    items.append((M.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0, [0, 0, 0, 0]))
    return items


def upload(master, items):
    master.mav.mission_count_send(master.target_system, master.target_component,
                                  len(items), M.MAV_MISSION_TYPE_MISSION)
    sent = set()
    while True:
        msg = master.recv_match(type=["MISSION_REQUEST_INT", "MISSION_REQUEST", "MISSION_ACK"],
                                blocking=True, timeout=5)
        if msg is None:
            raise RuntimeError("mission upload timed out")
        if msg.get_type() == "MISSION_ACK":
            name = M.enums["MAV_MISSION_RESULT"][msg.type].name
            print(f"  MISSION_ACK: {name} ({len(sent)}/{len(items)} items sent)")
            return msg.type == M.MAV_MISSION_ACCEPTED
        seq = msg.seq
        cmd, lat, lon, alt, p = items[seq]
        p = (list(p) + [0] * 7)[:7]
        has_position = cmd in (M.MAV_CMD_NAV_TAKEOFF, M.MAV_CMD_NAV_WAYPOINT)
        if has_position:
            x, y, z = int(lat * 1e7), int(lon * 1e7), alt
            frame = M.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
        else:
            # No coordinates: x/y carry params 5/6. INT32_MAX is the spec's "not used" value;
            # sending 0 instead means "set to 0", which PX4 can reject as out of range.
            x = y = UNUSED_INT
            z = p[6]
            frame = M.MAV_FRAME_MISSION
        master.mav.mission_item_int_send(
            master.target_system, master.target_component, seq, frame, cmd,
            0, 1, p[0], p[1], p[2], p[3], x, y, z, M.MAV_MISSION_TYPE_MISSION)
        sent.add(seq)


def command(master, cmd, params):
    p = list(params) + [0] * (7 - len(params))
    master.mav.command_long_send(master.target_system, master.target_component, cmd, 0, *p)
    end = time.time() + 5
    while time.time() < end:
        ack = master.recv_match(type="COMMAND_ACK", blocking=True, timeout=0.5)
        if ack and ack.command == cmd:
            return ack.result == M.MAV_RESULT_ACCEPTED
    return False


def main():
    master = mavutil.mavlink_connection(CONNECTION)
    master.wait_heartbeat()
    print(f"Heartbeat from system {master.target_system}")

    print("Waiting for a position fix...")
    pos = master.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=30)
    home_lat, home_lon = pos.lat / 1e7, pos.lon / 1e7
    print(f"  home: {home_lat:.6f}, {home_lon:.6f}")

    items = build_mission(home_lat, home_lon)
    print(f"Uploading {len(items)} mission items...")
    if not upload(master, items):
        print("Upload rejected, stopping.")
        return

    # PX4 keeps the last DO_SET_ACTUATOR value between flights, so a payload left
    # "on" by the previous mission would run as soon as the vehicle arms.
    # Force it off before arming. (A mission can't start with this item:
    # PX4 needs takeoff first, or the vehicle never leaves the ground.)
    nan = math.nan
    ok = command(master, M.MAV_CMD_DO_SET_ACTUATOR, [-1.0, nan, nan, nan, nan, nan, 0])
    print(f"Payload output forced off before arming: {'accepted' if ok else 'NOT accepted'}")

    print("Arming...")
    for _ in range(20):
        if command(master, M.MAV_CMD_COMPONENT_ARM_DISARM, [1]):
            break
        time.sleep(1)
    else:
        print("Could not arm.")
        return

    print("Starting mission...")
    command(master, M.MAV_CMD_MISSION_START, [0, len(items) - 1])

    rows, events = [], []
    release_t = None
    reached = set()  # PX4 re-sends MISSION_ITEM_REACHED about once a second; log each item once
    t0 = time.time()
    armed_seen = True
    while time.time() - t0 < 240:
        msg = master.recv_match(type=["GLOBAL_POSITION_INT", "MISSION_ITEM_REACHED",
                                      "STATUSTEXT", "HEARTBEAT", "MISSION_CURRENT"],
                                blocking=True, timeout=1)
        if msg is None:
            continue
        t = time.time() - t0
        kind = msg.get_type()
        if kind == "GLOBAL_POSITION_INT":
            rows.append((round(t, 2), msg.lat / 1e7, msg.lon / 1e7, msg.relative_alt / 1000))
        elif kind == "MISSION_ITEM_REACHED" and msg.seq not in reached:
            reached.add(msg.seq)
            if (msg.seq < len(items) and items[msg.seq][0] == M.MAV_CMD_DO_SET_ACTUATOR
                    and items[msg.seq][4][0] > 0):
                release_t = t
            cmd = M.enums["MAV_CMD"][items[msg.seq][0]].name if msg.seq < len(items) else "?"
            events.append((round(t, 1), f"reached item {msg.seq} ({cmd})"))
            print(f"  t={t:5.1f}s  reached item {msg.seq} ({cmd})")
        elif kind == "STATUSTEXT":
            events.append((round(t, 1), msg.text))
            print(f"  t={t:5.1f}s  PX4: {msg.text}")
        elif kind == "HEARTBEAT" and msg.get_srcSystem() == master.target_system:
            armed = bool(msg.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)
            if armed_seen and not armed and t > 10:
                print(f"  t={t:5.1f}s  disarmed: mission complete")
                break
            armed_seen = armed

    os.makedirs("results", exist_ok=True)
    with open("results/mission_flight.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "lat", "lon", "rel_alt_m"])
        w.writerows(rows)
    with open("results/mission_events.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "event"])
        w.writerows(events)
    print(f"Saved {len(rows)} position samples to results/mission_flight.csv")

    plot(home_lat, home_lon, items, rows, release_t)


def plot(home_lat, home_lon, items, rows, release_t=None):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib not installed; skipping plot")
        return

    def to_ne(lat, lon):
        n = math.radians(lat - home_lat) * EARTH_R
        e = math.radians(lon - home_lon) * EARTH_R * math.cos(math.radians(home_lat))
        return n, e

    plan = [(0.0, 0.0)] + [to_ne(lat, lon) for c, lat, lon, _, _ in items
                           if c == M.MAV_CMD_NAV_WAYPOINT] + [(0.0, 0.0)]
    flown = [to_ne(lat, lon) for _, lat, lon, _ in rows]
    drop_ne = plan[PAYLOAD_AT]

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11, 4.5))
    ax1.plot([e for _, e in plan], [n for n, _ in plan], "o--", color="#888", label="Planned")
    ax1.plot([e for _, e in flown], [n for n, _ in flown], color="#1f77b4", label="Flown")
    ax1.plot(drop_ne[1], drop_ne[0], "o", ms=14, mfc="none", mec="#d62728", mew=2, label="Planned drop point")
    if release_t is not None and rows:
        r = min(rows, key=lambda row: abs(row[0] - release_t))
        rn, re_ = to_ne(r[1], r[2])
        err = math.hypot(rn - drop_ne[0], re_ - drop_ne[1])
        ax1.plot(re_, rn, "*", ms=16, color="#d62728", label=f"Actual release ({err:.2f} m off)")
    ax1.set_xlabel("East (m)")
    ax1.set_ylabel("North (m)")
    ax1.set_aspect("equal")
    ax1.set_title("Planned vs flown path")
    ax1.legend(loc="center")
    ax2.plot([r[0] for r in rows], [r[3] for r in rows], color="#1f77b4")
    ax2.axhline(ALT, ls="--", color="#888", label=f"Mission altitude ({ALT:.0f} m)")
    ax2.set_xlabel("Time (s)")
    ax2.set_ylabel("Altitude above home (m)")
    ax2.set_title("Altitude")
    ax2.legend()
    fig.tight_layout()
    os.makedirs("images", exist_ok=True)
    fig.savefig("images/mission_payload.png", dpi=130)
    print("Saved plot to images/mission_payload.png")


if __name__ == "__main__":
    main()
