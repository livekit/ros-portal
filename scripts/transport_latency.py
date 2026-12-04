#!/usr/bin/env python3
"""Measure ROS 2 topic round-trip latency through a configured transport."""

import argparse
import json
import math
import time
import uuid

PING = "/transport_benchmark/ping"
PONG = "/transport_benchmark/pong"
DEPTH = 10


def measure(node, args):
    import rclpy
    from std_msgs.msg import String

    publisher = node.create_publisher(String, PING, DEPTH)
    prefix = uuid.uuid4().hex
    sequence_width = len(str(args.warmup + args.count - 1))
    padding = "x" * (args.bytes - len(prefix) - 1 - sequence_width)
    pending = {}
    samples_ms = [None] * args.count
    warmup_received = 0

    def receive(message):
        nonlocal warmup_received
        received_at = time.monotonic()
        probe = pending.pop(message.data, None)
        if probe is None:
            return
        sequence, sent_at = probe
        elapsed = received_at - sent_at
        if elapsed <= args.timeout:
            if sequence < args.warmup:
                warmup_received += 1
            else:
                samples_ms[sequence - args.warmup] = elapsed * 1000

    node.create_subscription(String, PONG, receive, DEPTH)

    def spin_until(deadline):
        while rclpy.ok():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return
            rclpy.spin_once(node, timeout_sec=remaining)

    for sequence in range(args.warmup + args.count):
        if not rclpy.ok():
            return 130
        message = String(data=f"{prefix}:{sequence:0{sequence_width}d}{padding}")
        sent_at = time.monotonic()
        pending[message.data] = (sequence, sent_at)
        publisher.publish(message)
        if sequence + 1 < args.warmup + args.count:
            spin_until(sent_at + 1 / args.rate)

    spin_until(sent_at + args.timeout)
    if not rclpy.ok():
        return 130

    received = sorted(sample for sample in samples_ms if sample is not None)
    percentiles = {
        f"p{p}": received[math.ceil(len(received) * p / 100) - 1] if received else None
        for p in (50, 95, 99)
    }
    print(json.dumps({
        "label": args.label,
        "payload_bytes": args.bytes,
        "rate_hz": args.rate,
        "timeout_s": args.timeout,
        "warmup_sent": args.warmup,
        "warmup_received": warmup_received,
        "sent": args.count,
        "received": len(received),
        "missed": args.count - len(received),
        "rtt_ms": percentiles,
        "samples_ms": samples_ms,
    }))
    return 0 if received else 1


def relay_rosbridge(node, args):
    import rclpy
    import roslibpy
    from std_msgs.msg import String

    client = roslibpy.Ros(host=args.host, port=args.port, is_secure=args.tls)
    try:
        client.run()
        remote_ping = roslibpy.Topic(client, PING, "std_msgs/msg/String", queue_size=DEPTH)
        remote_ping.advertise()
        pong = node.create_publisher(String, PONG, DEPTH)
        roslibpy.Topic(client, PONG, "std_msgs/msg/String").subscribe(
            lambda message: pong.publish(String(data=message["data"]))
        )
        node.create_subscription(
            String, PING,
            lambda message: remote_ping.publish(roslibpy.Message({"data": message.data})),
            DEPTH,
        )
        rclpy.spin(node)
    finally:
        client.terminate()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="role", required=True)
    commands.add_parser("echo", help="Return incoming probes on the robot")
    sender = commands.add_parser("send", help="Send probes and print one JSON result")
    sender.add_argument("--label", required=True, help="Transport, network profile, and trial")
    sender.add_argument("--count", type=int, default=1000)
    sender.add_argument("--warmup", type=int, default=50)
    sender.add_argument("--rate", type=float, default=10, help="Probes per second")
    sender.add_argument("--bytes", type=int, default=256, help="Bytes in the ROS String data")
    sender.add_argument("--timeout", type=float, default=2, help="Seconds to wait per reply")
    relay = commands.add_parser("rosbridge", help="Relay viewer topics over a rosbridge WebSocket")
    relay.add_argument("host")
    relay.add_argument("--port", type=int, default=9090)
    relay.add_argument("--tls", action="store_true")
    args = parser.parse_args()

    if args.role == "send":
        if args.count < 1 or args.warmup < 0:
            sender.error("Use a positive count and a nonnegative warmup count.")
        minimum_bytes = 33 + len(str(args.count + args.warmup - 1))
        if args.bytes < minimum_bytes:
            sender.error(f"Use at least {minimum_bytes} payload bytes for this probe count.")
        if any(not math.isfinite(value) or value <= 0 for value in (args.rate, args.timeout)):
            sender.error("Use finite, positive values for rate and timeout.")

    import rclpy
    from rclpy.executors import ExternalShutdownException
    from std_msgs.msg import String

    rclpy.init(args=[])
    node = rclpy.create_node(f"transport_benchmark_{args.role}")
    try:
        if args.role == "send":
            return measure(node, args)
        if args.role == "rosbridge":
            relay_rosbridge(node, args)
        else:
            publisher = node.create_publisher(String, PONG, DEPTH)
            node.create_subscription(String, PING, publisher.publish, DEPTH)
            rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        return 130
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
