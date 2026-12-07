# Architecture

`ros_portal` is a ROS2 node that bridges selected ROS2 topics and
services to other participants in a LiveKit room. It uses
[LiveKit DataTracks](https://docs.livekit.io/transport/data/data-tracks/) for
ROS message streaming and [LiveKit RPC](https://docs.livekit.io/transport/data/rpc/)
for remote introspection and latched-topic delivery. It also bridges native
LiveKit video and audio tracks to and from typed ROS topics.

## ROS Portal Node

ROS Portal is implemented as a single ROS2 node (`RosPortal`) that:

1. Parses parameters from a YAML config declaring which topics and services to
   route.
2. Waits for ROS graph-change events, then takes one shared snapshot with
   `get_topic_names_and_types()`. This is a DDS graph-cache lookup and does not
   add traffic to the network or affect other nodes.
3. Matches discovered topics against the configured ECMAScript regular
   expressions.
4. Creates subscriptions for each newly matched topic, using a QoS profile
   aggregated from all active publishers.
5. Uses a typed subscription for `sensor_msgs/msg/Image` topics so frames can be
   pushed into a LiveKit video track.
6. Uses typed subscriptions for outbound of `foxglove_msgs::RawAudio`,
   `foxglove_msgs::CompressedAudio`, `audio_common_msgs::AudioData`/`audio_common_msgs::AudioDataStamped`
   topics with their sibling `audio_common_msgs::AudioInfo`. A bounded worker
   assembles PCM and publishes a native audio track.
   `CompressedAudio` topics, and for `audio_common_msgs` `AudioData` and
   `AudioDataStamped` topics with their sibling `audio_info`. A bounded worker
   assembles PCM and publishes a native audio track.
7. Uses `rclcpp::GenericSubscription` for other topics and forwards raw
   CDR-serialized bytes over a
   [LiveKit DataTrack](https://docs.livekit.io/transport/data/data-tracks/) with
   a self-contained ROS message schema.
8. Subscribes to allowed remote LiveKit data tracks, validates their schemas
   against the local ROS installation, and republishes accepted CDR payloads
   into ROS using the track name as the local topic name.
9. Reads decoded frames from admitted remote video and audio tracks and
   republishes them through typed ROS publishers.

`RosPortal` is registered directly as the `ros_portal::RosPortal` component.
Its constructor prepares local resources; the one-second connection timer
resolves credentials and connects once the executor is spinning. The standalone
executable uses the same constructor and retains its configurable executor.

The supported component layout has one ROS Portal in a single-threaded
container. The node initializes the process-wide LiveKit SDK and releases it
only after disconnecting its room, detaching callbacks, stopping graph
monitoring, and joining reader workers. There is no runtime reference count or
separate manager. Construction fails if LiveKit::initialize() fails.
Concurrent SDK lifecycle ownership in a single process is unsupported.

Topic and latched-topic forwarders receive explicit ROS node interfaces rather
than a shared or borrowed enclosing node. This allows construction before
shared node ownership exists. Publisher and interface handles retain the
ownership required by ROS APIs; owned helpers remain `std::unique_ptr` members.
SDK callbacks and background workers still run concurrently with the executor.

## Topic Discovery

For outbound topic patterns, ROS Portal reconciles subscriptions after each ROS
graph-change event. It creates subscriptions for newly matched topics and
removes subscriptions whose publishers have remained absent for 30 seconds.
When a publisher for a matching topic reappears, ROS Portal recreates the
subscription.

Graph changes wake discovery immediately. Its only timed wake-up is to revisit
a subscription when its 30-second publisher-absence grace period expires; this
timeout is derived from the grace period and is not configurable.

## Message-Type Handling

| ROS2 message type | LiveKit track type | Wire format | Behavior |
| --- | --- | --- | --- |
| `sensor_msgs/msg/Image` | Video track | RGBA pixels | A `livekit::VideoSource` and `livekit::LocalVideoTrack` are created lazily on the first received frame. Each callback converts the image to RGBA and pushes the frame through `VideoSource::captureFrame()`. Supported encodings are `rgba8`, `rgb8`, `bgr8`, `bgra8`, and `mono8`. |
| `foxglove_msgs::RawAudio` or `foxglove_msgs::CompressedAudio`, `audio_common_msgs::AudioData` or `audio_common_msgs::AudioDataStamped` | AudioTrack | Mono signed 16-bit PCM at the SDK boundary | A worker decodes Opus, MP3, or PCM, mixes it to mono, and paces 10 ms frames for a lazily published `livekit::LocalAudioTrack`. A bounded `livekit::AudioStream` reader publishes PCM for ROS as the audio type already on the topic, or `RawAudio`. |
| Other types | [DataTrack](https://docs.livekit.io/transport/data/data-tracks/) | ROS 2 CDR | A generic subscription is created using the type string discovered from the ROS graph. Incoming serialized message buffers are pushed verbatim onto a `livekit::LocalDataTrack`. |

The data-track payload is the unmodified CDR byte stream produced by the
publisher. ROS Portal registers the matching recursive ROS message definition
with LiveKit so consumers can discover the schema needed to decode it.

For LiveKit-to-ROS data tracks, the track name supplies the ROS topic name and
the schema ID supplies a candidate ROS message type. An existing local graph
type takes precedence. Before creating an `rclcpp::GenericPublisher`, ROS Portal
requires the remote schema encoding, SHA-256 hash, and exact definition text to
match the locally rendered definition. See
[Data Track Schema Design](schema.md) for the wire contract and validation
flow.

```text
ROS topic publisher
  -> RosPortal subscription
  -> LiveKit local video, audio, or data track
  -> LiveKit room
  -> remote ROS Portal node
  -> ROS publisher
```

## LiveKit-To-ROS Topic Names

Inbound tracks use the LiveKit track name as the ROS topic name:

```text
LiveKit data track: /odom/global
ROS topic:          /odom/global
```

Track names without a leading `/` are normalized to absolute ROS topic paths.
When the matching inbound topic sets `preserve_id: true`, the publishing
participant's sanitized identity is prepended to the local topic name. See
[Configuration](../configuration.md#preserving-the-publisher-identity).

## Topic Direction

Topic direction controls which streams cross ROS Portal:

- `out`: allow ROS-to-LiveKit forwarding.
- `in`: allow LiveKit-to-ROS forwarding.
- `bidirectional`: allow both directions.

Only forwarding streams that are needed keeps unnecessary traffic off the
LiveKit connection, which matters on constrained links.

Services are different. They only accept `direction: "out"` because ROS Portal
does not mirror the ROS2 service graph in both directions. A service call is
point-to-point, so a route is fully described by the participant that answers
it.

## Remote ROS2 CLI Calls

ROS Portal exposes ROS2 services backed by
[LiveKit RPC](https://docs.livekit.io/transport/data/rpc/) that run a subset of
`ros2` CLI commands against other connected ROS Portal nodes, including:

- `ros2 topic list`
- `ros2 topic pub`
- `ros2 service list`
- `ros2 service call`
- `ros2 interface show`

See [Remote ROS2 CLI calls](../ros2_cli_calls.md) for request fields and sample
service calls.

## QoS Determination

ROS Portal determines subscriber QoS by aggregating all publisher endpoints for
a topic, following the same approach as `ros2 topic echo` and Foxglove bridge:

- **Depth:** sum each publisher's history depth, using a minimum of `1` per
  publisher for RMW implementations that report `0`, then clamp to
  `[min_qos_depth, max_qos_depth]`.
- **Reliability:** use `RELIABLE` only when all publishers advertise
  `RELIABLE`. Mixed policies fall back to `BEST_EFFORT` so the subscriber can
  connect to every publisher. Topics matching `best_effort_qos_topics` are
  forced to `BEST_EFFORT`.
- **Durability:** use `TRANSIENT_LOCAL` only when all publishers advertise
  `TRANSIENT_LOCAL`; otherwise use `VOLATILE`.

ROS Portal does not currently register subscription QoS event callbacks.
