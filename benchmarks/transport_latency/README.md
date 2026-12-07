# ROS 2 transport latency benchmark

The viewer publishes a ROS 2 message on `/transport_benchmark/ping`. The robot
echoes that message on `/transport_benchmark/pong`. The viewer measures
round-trip time (RTT) with its monotonic clock. RTT includes ROS delivery,
bridge processing, both network legs, and the remote echo.

## Run a trial

Use two Linux hosts or VMs with ROS 2 Jazzy, `rclpy`, and `std_msgs`. Source
the ROS environment in each shell. Keep `ROS_DOMAIN_ID=42` on the robot and
`ROS_DOMAIN_ID=100` on the viewer for bridged paths. For the VPN path, use
domain 42 on both hosts.

Start the echo on the robot.

```bash
python3 scripts/transport_latency.py echo
```

Start one of the paths below. On the viewer, run the probe from the repository root.

```bash
python3 scripts/transport_latency.py send --label livekit-clean-1 > livekit-clean-1.json
```

Each trial sends 50 warmup probes, then 1,000 measured probes at 10 Hz. Each
probe contains 256 bytes of ASCII data in a `std_msgs/msg/String`. The viewer
gives each probe two seconds to return. The script accepts `--warmup`,
`--count`, `--rate`, `--bytes`, and `--timeout` overrides.

The output includes the warmup reply count, p50/p95/p99 RTT, and the count of
missed replies. Percentiles use successful replies and the nearest-rank
method. The `samples_ms` array gives the RTT for each measured probe in send
order. A null value means that the probe missed its deadline. The script
returns status 1 if every measured probe misses its deadline.

For a local smoke test, run both commands in the same ROS domain. Give the
sender `--count 20 --warmup 20` and make sure that all 20 measured probes
return. Repeat with different domains and the bridge stopped. Make sure
that every measured probe misses its deadline.

## Configure each path

### LiveKit Portal

Use one Portal per host and one room on a self-hosted LiveKit server. Give each
Portal its own participant identity. Set `LIVEKIT_URL` and `LIVEKIT_TOKEN` on
each host. Follow the [Portal setup guide](../../docs/running.md) for server
and token setup.

Launch the viewer Portal.

```bash
ros2 launch ros_portal ros_portal.launch.py config_path:="$PWD/benchmarks/transport_latency/livekit_viewer.yaml"
```

Launch the robot Portal.

```bash
ros2 launch ros_portal ros_portal.launch.py config_path:="$PWD/benchmarks/transport_latency/livekit_robot.yaml"
```

These routes use the default `ros2msg` DataTrack encoding. Record the selected
WebRTC transport from connection logs or WebRTC stats. The
[Portal diagnostics](../../docs/diagnostics.md) include the candidate pair
state and network RTT.

### VPN with DDS

Use Tailscale on both hosts. On this path, use the same DDS implementation
and domain on both hosts. Bind DDS to `tailscale0` and configure unicast
discovery using the peer's Tailscale IP address. For Cyclone DDS, use
`General/Interfaces/NetworkInterface[@name="tailscale0"]`,
`General/AllowMulticast=false`, and `Discovery/Peers/Peer[@Address]` in the
[Cyclone DDS configuration](https://cyclonedds.io/docs/cyclonedds/latest/config/config_file_reference.html).
Use `tailscale status` to record whether the path is direct or relayed.

### rosbridge

Install `rosbridge_suite` on the robot and `roslibpy` in the viewer's Python
environment. Start rosbridge on the robot, then run the relay on the viewer.
The relay publishes local requests over WebSocket and republishes remote
replies into the viewer's ROS graph.

```bash
# Robot
ros2 launch rosbridge_server rosbridge_websocket_launch.xml

# Viewer
python3 scripts/transport_latency.py rosbridge "$ROBOT_IP"
```

For a TLS profile, configure WSS on the server and pass
`--tls` to the relay. See the [rosbridge protocol](https://github.com/RobotWebTools/rosbridge_suite/blob/ros2/ROSBRIDGE_PROTOCOL.md).

### MQTT

Run one MQTT broker, such as Mosquitto, and one
[`mqtt_client`](https://github.com/ika-rwth-aachen/mqtt_client) node on each
host. Use the same broker on both hosts. Save this configuration as
`mqtt_viewer.yaml` and replace the broker hostname.

```yaml
/**:
  ros__parameters:
    broker:
      host: benchmark-broker.local
      port: 1883
    bridge:
      ros2mqtt:
        ros_topics: [/transport_benchmark/ping]
        /transport_benchmark/ping:
          mqtt_topic: transport_benchmark/ping
          primitive: true
      mqtt2ros:
        mqtt_topics: [transport_benchmark/pong]
        transport_benchmark/pong:
          ros_topic: /transport_benchmark/pong
          primitive: true
```

On the robot, swap `ping` and `pong` throughout the file and save it as
`mqtt_robot.yaml`. Use the default MQTT QoS 0 on both hosts. Launch the
viewer with the command below. On the robot, use `mqtt_robot.yaml`.

```bash
ros2 launch mqtt_client standalone.launch.xml params_file:="$PWD/mqtt_viewer.yaml"
```

### Zenoh

Use `zenoh-bridge-ros2dds` on both hosts. Start the robot bridge first. From
the viewer, connect to the robot's TCP port 7447.

```bash
# Robot
zenoh-bridge-ros2dds

# Viewer
zenoh-bridge-ros2dds -e "tcp/$ROBOT_IP:7447"
```

This path uses the [DDS bridge](https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds).
Record a different label if you test `rmw_zenoh`, TLS, or QUIC.

## Compare trials

Use the same hosts, software versions, payload settings, and traffic load
for each run. Record the effective DDS and transport delivery settings.
Record encryption, compression, and authentication for each path.

On a private test network, run a clean profile and an impaired profile. For
example, apply 40 ms delay, 10 ms jitter, 1% packet loss, and a 5 Mbit/s cap in
each direction at the robot's edge. Apply the profile to the underlying
network link so that VPN, broker, server, and relay traffic all traverse it.

Place the LiveKit server and MQTT broker on the viewer side of the impaired
link. Record where each endpoint, server, broker, and relay runs. Before
collecting data, stop the selected transport and make sure that no measured
probes return. This check detects a direct DDS route around the transport.

Repeat each transport and profile at least three times. Publish p50, p95,
p99, and missed replies for each trial. If warmup receives no replies,
investigate discovery or readiness before using that trial for a
steady-state comparison. Keep the raw JSON files with the network profile
and transport configuration.

If `jq` is available, display the trial labels, RTT percentiles in
milliseconds, and missed and sent counts in one table.

```bash
jq -r '[.label, .rtt_ms.p50, .rtt_ms.p95, .rtt_ms.p99, .missed, .sent]
  | map(if . == null then "N/A" else . end) | @tsv' *-clean-*.json *-impaired-*.json
```

### Plot local and remote clean results

Use a Python environment that has Matplotlib installed. Save the single-machine
probes as `<path>-local-<trial>.json`. Save the clean two-machine probes as
`<path>-clean-<trial>.json`. Use `dds` for direct local DDS and `tailscale-dds`
for remote DDS. Use `zenoh`, `mqtt`, `rosbridge`, and `livekit` for both runs.

```bash
python3 benchmarks/transport_latency/plot_latency.py \
  --local build/transport-latency-local/results \
  --remote build/transport-latency-two-host-20261207/results \
  --output build/transport-latency-plots
```

The script pools the raw samples for each path and calculates p50, p95, and
p99 from replies that met the deadline. It counts missed replies separately.

## Blog draft gaps

- The draft has a feature table and no benchmark results. It leaves the
  topology, security settings, QoS, workload, and network profile open.
- LiveKit can fall back to TCP or TURN. Tailscale can connect directly or
  use a relay. A generic UDP label hides both cases.
  [LiveKit connection types](https://docs.livekit.io/intro/basics/connect/)
  [Tailscale connection types](https://tailscale.com/docs/reference/connection-types)
- The draft groups WireGuard and Tailscale together for NAT traversal. The
  VPN row here uses Tailscale. Plain WireGuard needs reachable peer
  endpoints or a relay arrangement. A cloud service can join the tailnet when
  it can run a VPN client or use a routed network.
  [WireGuard quick start](https://www.wireguard.com/quickstart/)
  [Tailscale connectivity](https://tailscale.com/docs/reference/device-connectivity)
- MQTT and Zenoh each represent several possible configurations. This
  benchmark uses one MQTT bridge and one Zenoh path. State which version,
  broker, QoS, and transport produced each reported result.
- The Zenoh entry says that it has no congestion control. QUIC has
  congestion control at the transport layer. Describe the gap as a lack
  of built-in adaptive video encoding. [QUIC congestion control](https://www.rfc-editor.org/rfc/rfc9002.html)
- The draft mentions JSON Schema access for non-ROS clients. The listed
  topic routes use the default `ros2msg` encoding. A JSON example needs
  `encoding: jsonschema` on the outbound topics.
  [Portal configuration](https://docs.livekit.io/robotics/integrations/ros-portal/configuration/)
- Video latency and adaptation need a separate test. Use the same source and
  record capture-to-display delay, delivered frame rate, and freezes. The
  topic RTT trial provides no evidence for the draft's video claims.
- The pasted draft contains an image placeholder and names the intro and
  SLAM posts without their URLs.
