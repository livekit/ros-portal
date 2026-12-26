<!--BEGIN_BANNER_IMAGE-->

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="/.github/banner_dark.png">
  <source media="(prefers-color-scheme: light)" srcset="/.github/banner_light.png">
  <img style="width:100%;" alt="The LiveKit icon, the name of the repository and some sample code in the background." src="https://raw.githubusercontent.com/livekit/ros-portal/main/.github/banner_light.png">
</picture>

<!--END_BANNER_IMAGE-->

[![CI](https://github.com/livekit/ros-portal/actions/workflows/ci.yml/badge.svg)](https://github.com/livekit/ros-portal/actions/workflows/ci.yml)
[![Humble](https://img.shields.io/badge/ROS_2-Humble-blue)](https://github.com/livekit/ros-portal/releases/latest)
[![Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-blue)](https://github.com/livekit/ros-portal/releases/latest)
[![Kilted](https://img.shields.io/badge/ROS_2-Kilted-blue)](https://github.com/livekit/ros-portal/releases/latest)
[![Lyrical](https://img.shields.io/badge/ROS_2-Lyrical-blue)](https://github.com/livekit/ros-portal/releases/latest)

> [!IMPORTANT]
> LiveKit Portal for ROS is in early-access. APIs and configuration options may change during this period. Please raise an issue if you encounter bugs or undesired behavior.

# ROS Portal

ROS Portal connects a ROS 2 graph to other LiveKit participants (ROS 2 or not)
through LiveKit's real-time network, enabling access to your ROS 2 robot over the internet from
anywhere in the world. It forwards configured ROS topics as schema-described
[LiveKit DataTracks](https://docs.livekit.io/transport/data/data-tracks/),
republishes allowed remote tracks back into ROS, forwards configured service
calls over [LiveKit RPC](https://docs.livekit.io/transport/data/rpc/), and
streams `sensor_msgs/msg/Image` topics as LiveKit video. It also sends and
receives [LiveKit audio tracks](docs/configuration.md#audio-tracks). ROS Portal
enables low-latency teleoperation, monitoring, and robot-to-cloud communication
without exposing DDS across networks.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/assets/ros-portal-overview-dark.svg">
  <img alt="Two robots, each running ROS Portal inside its own ROS Graph, join one LiveKit room with an operator app and a recorder. Topics travel as Data Tracks with message schemas, image topics as Video Tracks, and service calls and ROS 2 CLI commands over LiveKit RPC." src="docs/assets/ros-portal-overview-light.svg" width="100%">
</picture>

## Quick Start

1. **[Install](docs/installation.md) ROS Portal.** [Download the `.deb`](https://github.com/livekit/ros-portal/releases/latest) for your ROS 2 distro and architecture and install, or skip the download if running from Docker. Install LiveKit CLI and server if running locally, or skip the server installation if connecting to your [LiveKit Cloud](https://cloud.livekit.io/) project.
2. **[Configure](docs/configuration.md) ROS Portal.** Set LiveKit credentials and create a `ros_portal.yaml` config file for the
   topics and services to forward.
3. **[Run](docs/running.md) ROS Portal.** Start a local LiveKit server or connect to your LiveKit Cloud
   project (via token environment variables), then run ROS Portal against your ROS graph.

   Or quickly run via [Docker](docs/docker.md) for your ROS distribution:

   ```bash
   # Assumptions:
   # LIVEKIT_URL and LIVEKIT_TOKEN are set in the environment
   # ros_portal.yaml exists in same location

   # Change to desired ROS distro, or skip this if already in a ROS environment
   export ROS_DISTRO=jazzy

   # Run the Docker container, passing in relevant environment, volume, and launch arguments
   docker run --rm \
     --network host \
     -e LIVEKIT_URL \
     -e LIVEKIT_TOKEN \
     --volume "$(pwd)/ros_portal.yaml:/config/ros_portal.yaml:ro" \
     livekit/ros-portal:$ROS_DISTRO \
     ros2 launch ros_portal ros_portal.launch.py \
     config_path:=/config/ros_portal.yaml
   ```

## User Guides

- [Installation](docs/installation.md): Installing LiveKit dependencies and ROS Portal.
- [Configuration](docs/configuration.md): Configuring LiveKit environment variables
  and the ROS Portal configuration file.
- [Running](docs/running.md): Running ROS Portal against LiveKit Cloud or local server.
- [Docker](docs/docker.md): Details for the ROS Portal Docker image.
- [Remote ROS2 CLI calls](docs/ros2_cli_calls.md): Remote `ros2` command services
  backed by [LiveKit RPC](https://docs.livekit.io/transport/data/rpc/).
- [Diagnostics](docs/diagnostics.md): `/diagnostics` fields and aggregator setup.
- [Tutorials](docs/tutorials.md): Run the ROS Turtlesim example across two graphs.

## Developer Guides

- [Development](docs/development.md): devcontainer layout, SSH agent
  forwarding, Docker image caching, and C++ tooling.
- [Testing](docs/testing.md): unit and integration test commands and required
  LiveKit test environment.
- [Current limitations](docs/limitations.md): known implementation limits and
  follow-up work.
- [Measuring Latency](docs/latency.md): latency measurement and analysis.

## Design Reference

- [Architecture](docs/design/architecture.md): ROS Portal data flow,
  [LiveKit DataTracks](https://docs.livekit.io/transport/data/data-tracks/),
  [LiveKit RPC](https://docs.livekit.io/transport/data/rpc/), message paths, and
  QoS selection.
- [Data-track schemas](docs/design/schema.md): ROS message schema transport,
  registration, validation, and failure behavior.

## Packages of Interest

- [`ros_portal`](src/ros_portal/README.md): ROS Portal node,
  launch files, default config, and ROS Portal-specific tests.
- [`ros_portal_config`](src/ros_portal_config/README.md):
  schema-driven YAML config parser and generated C++ config types.
- [`ros_portal_msgs`](src/ros_portal_msgs/README.md): custom service interfaces
  for remote `ros2` CLI operations.
- [`ros_portal_tutorials`](src/ros_portal_tutorials/README.md):
  tutorials for using ROS Portal in a variety of scenarios.

Other package READMEs under `src/` document package-specific setup, fixtures,
and examples.

## Robots and Use Cases
The following are complete robot stacks that consume ROS Portal as well as example use cases for ROS Portal.

- [`cobra_flex_ros`](https://github.com/livekit-examples/cobra_flex_ros):
  teleoperation for the Waveshare Cobra Flex rover.
- [`waver_ros`](https://github.com/livekit-examples/waver_ros): teleoperation and
  autonomous navigation for the 4-wheeled Waveshare WAVE ROVER on a Raspberry Pi.
- [`remote_ros_slam`](https://github.com/livekit-examples/remote_ros_slam): offload perception (SLAM and scene reconstruction) to a remote GPU.
- coming soon: a voice assistant that can give insights into your ROS 2 robot!

<!--BEGIN_REPO_NAV-->
<br/><table>
<thead><tr><th colspan="2">LiveKit Ecosystem</th></tr></thead>
<tbody>
<tr><td>Agents SDKs</td><td><a href="https://github.com/livekit/agents">Python</a> · <a href="https://github.com/livekit/agents-js">Node.js</a></td></tr><tr></tr>
<tr><td>LiveKit SDKs</td><td><a href="https://github.com/livekit/client-sdk-js">Browser</a> · <a href="https://github.com/livekit/client-sdk-swift">Swift</a> · <a href="https://github.com/livekit/client-sdk-android">Android</a> · <a href="https://github.com/livekit/client-sdk-flutter">Flutter</a> · <a href="https://github.com/livekit/client-sdk-react-native">React Native</a> · <a href="https://github.com/livekit/rust-sdks">Rust</a> · <a href="https://github.com/livekit/node-sdks">Node.js</a> · <a href="https://github.com/livekit/python-sdks">Python</a> · <a href="https://github.com/livekit/client-sdk-unity">Unity</a> · <a href="https://github.com/livekit/client-sdk-unity-web">Unity (WebGL)</a> · <a href="https://github.com/livekit/client-sdk-esp32">ESP32</a> · <a href="https://github.com/livekit/client-sdk-cpp">C++</a></td></tr><tr></tr>
<tr><td>Robotics</td><td><a href="https://github.com/livekit/portal">Portal</a> · <b>Portal for ROS</b></td></tr><tr></tr>
<tr><td>Starter Apps</td><td><a href="https://github.com/livekit-examples/agent-starter-python">Python Agent</a> · <a href="https://github.com/livekit-examples/agent-starter-node">TypeScript Agent</a> · <a href="https://github.com/livekit-examples/agent-starter-react">React App</a> · <a href="https://github.com/livekit-examples/agent-starter-swift">SwiftUI App</a> · <a href="https://github.com/livekit-examples/agent-starter-android">Android App</a> · <a href="https://github.com/livekit-examples/agent-starter-flutter">Flutter App</a> · <a href="https://github.com/livekit-examples/agent-starter-react-native">React Native App</a> · <a href="https://github.com/livekit-examples/agent-starter-embed">Web Embed</a></td></tr><tr></tr>
<tr><td>UI Components</td><td><a href="https://github.com/livekit/components-js">React</a> · <a href="https://github.com/livekit/components-android">Android Compose</a> · <a href="https://github.com/livekit/components-swift">SwiftUI</a> · <a href="https://github.com/livekit/components-flutter">Flutter</a></td></tr><tr></tr>
<tr><td>Server APIs</td><td><a href="https://github.com/livekit/node-sdks">Node.js</a> · <a href="https://github.com/livekit/server-sdk-go">Golang</a> · <a href="https://github.com/livekit/server-sdk-ruby">Ruby</a> · <a href="https://github.com/livekit/server-sdk-kotlin">Java/Kotlin</a> · <a href="https://github.com/livekit/python-sdks">Python</a> · <a href="https://github.com/livekit/rust-sdks">Rust</a> · <a href="https://github.com/agence104/livekit-server-sdk-php">PHP (community)</a> · <a href="https://github.com/pabloFuente/livekit-server-sdk-dotnet">.NET (community)</a></td></tr><tr></tr>
<tr><td>Resources</td><td><a href="https://docs.livekit.io">Docs</a> · <a href="https://docs.livekit.io/mcp">Docs MCP Server</a> · <a href="https://github.com/livekit/livekit-cli">CLI</a> · <a href="https://cloud.livekit.io">LiveKit Cloud</a></td></tr><tr></tr>
<tr><td>LiveKit Server OSS</td><td><a href="https://github.com/livekit/livekit">LiveKit server</a> · <a href="https://github.com/livekit/egress">Egress</a> · <a href="https://github.com/livekit/ingress">Ingress</a> · <a href="https://github.com/livekit/sip">SIP</a></td></tr><tr></tr>
<tr><td>Community</td><td><a href="https://community.livekit.io">Developer Community</a> · <a href="https://livekit.io/join-slack">Slack</a> · <a href="https://x.com/livekit">X</a> · <a href="https://www.youtube.com/@livekit_io">YouTube</a></td></tr>
</tbody>
</table>
<!--END_REPO_NAV-->
