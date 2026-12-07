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

- Only `foxglove_msgs/msg/RawAudio`, `foxglove_msgs/msg/CompressedAudio`,
  `audio_common_msgs/msg/AudioData`, and `audio_common_msgs/msg/AudioDataStamped`
  topics are sent as audio tracks.
- Every outbound topic of these types becomes an audio track, including
  topics matched by a regex such as `.*`. You cannot send them as data tracks.
- Outbound `RawAudio` must be `pcm-s16`. Outbound `CompressedAudio` must be
  `opus`, with one packet per message. Outbound `audio_common_msgs` audio must
  be `wave` or `mp3`. ROS Portal drops other messages and logs a throttled
  error.
- The outbound sample rate must be from 8 to 48 kHz in steps of 100 Hz. MP3
  streams at 11.025 or 22.05 kHz are rejected.
- ROS Portal averages all input channels to mono. Stereo is not sent.
- The sample rate of an outbound topic is fixed by its first message. If the
  rate changes, restart the node.
- `audio_common_msgs` audio uses the AudioInfo on `audio_info` in the same
  namespace. All audio topics in one namespace share that AudioInfo. Chunks
  that arrive before the first AudioInfo are dropped.
- ROS Portal holds each MP3 frame until the next frame header arrives. This
  adds one frame of latency, about 24 to 72 ms.
- Opus input is decoded to 48 kHz mono. The pinned LiveKit C++ SDK also
  decodes incoming tracks to 48 kHz mono.
- Inbound audio is published as `foxglove_msgs/msg/RawAudio` with `pcm-s16`,
  or as `audio_common_msgs/msg/AudioData` or
  `audio_common_msgs/msg/AudioDataStamped` with `wave` `S16LE` audio. ROS
  Portal does not publish `foxglove_msgs/msg/CompressedAudio` or MP3.
- ROS Portal selects the inbound output type once, when it admits the track.
  Start an `audio_common_msgs/msg/AudioData` or
  `audio_common_msgs/msg/AudioDataStamped` subscriber before the remote track
  arrives. If you start it later, ROS Portal publishes
  `foxglove_msgs/msg/RawAudio` and ignores the new subscriber.
- ROS Portal ignores an inbound audio track if its output topic already has
  an endpoint of another type, or endpoints of more than one type.
- Inbound audio tracks match configured topics by exact name, not by regex.
- A ROS output topic carries one incoming audio track. Use distinct topic names
  or `preserve_id` for multiple participants.
- Received audio timestamps use the receiver's ROS clock.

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
