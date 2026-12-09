# Current Limitations

## ROS2 Composition

In a composition-based deployment of ROS Portal:
- Only one ROS Portal instance may be launched
- No other ROS nodes may use LiveKit, as ROS Portal uniquely owns the SDK lifecycle
- Construction fails if LiveKit::initialize() fails.

If this is a limitation of your ability to use ROS Portal, please raise an issue.

## Video Tracks
- `VideoSource` and `LocalVideoTrack` are created from the first received image
  dimensions. If camera resolution changes mid-stream, the track is not
  recreated.
- Only `rgba8`, `rgb8`, `bgr8`, `bgra8`, and `mono8` encodings are handled.
  Other encodings are dropped with a throttled warning.
- Outbound `sensor_msgs/CompressedImage` topics support JPEG only. Each frame
  is decoded on the CPU before LiveKit encodes it as video. A 1472x1440 frame
  takes about 6.5 ms to decode on an aarch64 devcontainer.
- Packed `rgba8`, `bgra8`, and `rgb8` image buffers are moved into LiveKit
  frames without a pixel copy inside ROS Portal. ROS delivery may still copy
  when publishers or other subscribers require it. `bgr8`, `mono8`, and images
  with row padding need one CPU pass inside the subscription callback. The LiveKit SDK then converts each frame to I420.
- Inbound video tracks are republished only as JPEG `sensor_msgs/CompressedImage`
  at a fixed quality of 90. The LiveKit SDK gives decoded frames only, so the
  receiver decodes and then encodes each frame again on the CPU.
- Inbound video tracks match configured topics by exact name, not by regex.

## Audio Tracks

### Upgrade behavior

ROS Portal sends supported audio message types over LiveKit audio tracks.
This includes topics matched by a broad pattern such as `.*`. If an existing
client reads one of these topics from a data track, update the client to
subscribe to a LiveKit audio track. See the
[supported audio message types](configuration.md#audio-tracks).

If the receiving ROS Portal uses the built-in `.*` configuration, give it an
explicit inbound entry for each audio track name. The `.*` pattern matches
incoming data tracks. Incoming audio tracks need exact topic names.

### Audio formats

ROS Portal sends and receives mono audio. Outbound sample rates must be between
8 and 48 kHz in steps of 100 Hz. For example, MP3 streams at 11.025 or 22.05 kHz
fall outside these steps. The first valid audio chunk fixes the sample rate
for the current track. If you change the rate, restart ROS Portal to use
the new rate.

ROS Portal waits for the next MP3 frame header before it decodes the current
frame. This adds about 24 to 72 ms of delay. For incoming audio, ROS Portal
publishes uncompressed PCM at 48 kHz. See
[Receive audio](configuration.md#receive-audio) for the ROS output types.

### Topic names and formats

An inbound audio track must match the configured topic name exactly. Each
ROS output topic carries one incoming audio track. If participants use the
same track name, set `preserve_id: true` to give each participant a separate
ROS output topic.

All `audio_common_msgs` audio topics in one ROS namespace share the same
`audio_info` name. If audio sources use different formats, put them in
separate namespaces. Start the typed ROS subscriber before the remote track
arrives to select `AudioData` or `AudioDataStamped` output.

## ROS Distributions

- On Humble, cancel and join an executor before destroying any node it still
  owns. Humble's executor can keep dangling references to a removed node's wait
  set, which leads to `rcl_wait` crashes or
  `guard condition implementation is invalid`. If other nodes on that executor
  must keep running, replace the executor rather than resume it. Jazzy and newer
  are unaffected.
- Message schemas use the `rosbag2` renderer when available, otherwise a bundled
  byte-compatible fallback (Humble). Unit tests compare both where the `rosbag2`
  API exists.
- Schema identity is a SHA-256 of the rendered `.msg` text as shipped, comments
  included. Distros ship non-identical `.msg` files, so the same type can hash
  differently across distributions and reject peer data tracks. Keep both ends
  of a session on the same distro.
- On Lyrical, `rmw_fastrtps` adds a hidden `<topic>/_buf_<backend>` topic for
  each publisher of a message with buffer fields, such as `sensor_msgs/Image`.
  It carries the same samples as `<topic>`. If an outbound pattern matches one
  of these topics, ROS Portal does not forward it.

## General

- Once a subscription is created, it is never removed, even if the publisher
  disappears.
- Config changes require the installed YAML file to be refreshed. Rebuild after
  editing the source YAML, or use `--symlink-install` during development.
- CMake linking around LiveKit SDK artifacts is still more fragile than it
  should be and depends on expected SDK artifact layout.
