"""
MAVLink 2 message signing test for PX4 SITL.

Checks, against a running PX4 SITL instance:
  1. Before signing: an unsigned command is accepted (baseline)
  2. SETUP_SIGNING provisions a secret key on the vehicle
  3. With signing on: an unsigned command gets no response (dropped)
  4. A command signed with the correct key is accepted
  5. A command signed with the wrong key gets no response
  6. Replaying an exact copy of a signed packet gets no response
  7. An UNSIGNED request to disable signing is refused
  8. A SIGNED request to disable signing works; unsigned commands work again

Run PX4 SITL first, then:
    pip install pymavlink
    python3 px4_signing_test.py
"""
import os
import time

os.environ["MAVLINK20"] = "1"  # signing only exists in MAVLink 2
from pymavlink import mavutil  # noqa: E402

CONNECTION = "udpin:0.0.0.0:14540"
GOOD_KEY = bytes(range(1, 33))           # 32-byte demo key: never reuse on a real vehicle
WRONG_KEY = bytes(range(101, 133))
BLANK_KEY = bytes(32)

# The command used as a probe: ask PX4 to send AUTOPILOT_VERSION.
# It's harmless and PX4 always ACKs it when it accepts the message.
PROBE = mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE
PROBE_PARAMS = [mavutil.mavlink.MAVLINK_MSG_ID_AUTOPILOT_VERSION, 0, 0, 0, 0, 0, 0]


def signing_timestamp():
    """MAVLink signing time: units of 10 microseconds since 1 Jan 2015 (UTC)."""
    return int((time.time() - 1420070400) * 100000)


def drain(master):
    while master.recv_match(blocking=False) is not None:
        pass


def listen_with_good_key(master):
    """Check PX4's replies with the correct key, without signing what we send.

    pymavlink uses one key both to sign outgoing messages and to verify incoming
    ones. Without this, a test that sends with a wrong key (or none) would also
    throw away PX4's signed reply, and 'no response' would prove nothing.
    """
    master.setup_signing(GOOD_KEY, sign_outgoing=False)


def wait_ack(master, command, timeout=3.0):
    """Return (ack or None, heartbeats seen). Heartbeats prove the link is alive."""
    end = time.time() + timeout
    heartbeats = 0
    while time.time() < end:
        msg = master.recv_match(type=["COMMAND_ACK", "HEARTBEAT"], blocking=True, timeout=0.2)
        if msg is None:
            continue
        if msg.get_type() == "HEARTBEAT":
            heartbeats += 1
        elif msg.command == command:
            return msg, heartbeats
    return None, heartbeats


def send_probe(master, after_send=None):
    drain(master)
    master.mav.command_long_send(master.target_system, master.target_component,
                                 PROBE, 0, *PROBE_PARAMS)
    if after_send:
        after_send()
    return wait_ack(master, PROBE)


def result(name, reply, expect_ack):
    ack, heartbeats = reply
    if ack:
        got = "ACK " + mavutil.mavlink.enums["MAV_RESULT"][ack.result].name
    else:
        got = f"no response (link alive: {heartbeats} heartbeats received)"
    ok = (ack is not None) == expect_ack and (ack is not None or heartbeats > 0)
    print(f"[{'PASS' if ok else 'FAIL'}] {name}: {got}")
    return ok


def main():
    master = mavutil.mavlink_connection(CONNECTION)
    master.wait_heartbeat()
    print(f"Heartbeat from system {master.target_system}, component {master.target_component}\n")
    passed = []

    # 1. Baseline
    passed.append(result("1. Unsigned command, signing off", send_probe(master), True))

    # 2. Provision the key on the vehicle, then sign our own outgoing messages
    master.mav.setup_signing_send(master.target_system, master.target_component,
                                  list(GOOD_KEY), signing_timestamp())
    time.sleep(1)
    print("2. Sent SETUP_SIGNING with the shared key")

    # 3. Unsigned command now (we can still verify PX4's signed replies)
    listen_with_good_key(master)
    passed.append(result("3. Unsigned command, signing on", send_probe(master), False))

    # 4. Correct key
    master.setup_signing(GOOD_KEY, sign_outgoing=True)
    passed.append(result("4. Signed with correct key", send_probe(master), True))

    # 5. Wrong key
    master.setup_signing(WRONG_KEY, sign_outgoing=True)
    passed.append(result("5. Signed with wrong key", send_probe(master, lambda: listen_with_good_key(master)), False))

    # 6. Replay: sign one packet with the right key, send it, then resend the same bytes
    master.setup_signing(GOOD_KEY, sign_outgoing=True)
    drain(master)
    msg = master.mav.command_long_encode(master.target_system, master.target_component,
                                         PROBE, 0, *PROBE_PARAMS)
    master.mav.send(msg)
    first = wait_ack(master, PROBE)
    listen_with_good_key(master)  # replay below is raw bytes, so no signing on our side
    captured = msg.get_msgbuf()
    time.sleep(1)
    drain(master)
    master.write(captured)  # identical bytes, same signature, same (old) timestamp
    passed.append(result("6a. Original signed packet", first, True))
    passed.append(result("6b. Replayed copy of that packet", wait_ack(master, PROBE), False))

    # 7. Unsigned request to disable signing must be refused
    master.mav.setup_signing_send(master.target_system, master.target_component, list(BLANK_KEY), 0)
    time.sleep(1)
    passed.append(result("7a. Unsigned command after UNSIGNED disable request (should still be dropped)",
                         send_probe(master), False))
    master.setup_signing(GOOD_KEY, sign_outgoing=True)
    passed.append(result("7b. Signed command still accepted", send_probe(master), True))

    # 8. Signed disable request, then plain unsigned traffic works again
    master.mav.setup_signing_send(master.target_system, master.target_component, list(BLANK_KEY), 0)
    time.sleep(1)
    master.disable_signing()
    passed.append(result("8. Unsigned command after SIGNED disable request", send_probe(master), True))

    print(f"\n{sum(passed)}/{len(passed)} checks passed")


if __name__ == "__main__":
    main()
