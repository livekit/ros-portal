# Jabra Speakerphone ROS

Connects a USB speakerphone to the ROS graph with `foxglove_msgs/msg/RawAudio`
(`pcm-s16`), the format ROS Portal audio tracks use. It was developed with a
Jabra Speak 510, but any duplex USB sound card should work.

- **Mic → ROS:** published on `mic_topic`, at the mic's own rate and channels, in 20 ms messages.
- **ROS → speaker:** any `foxglove_msgs/msg/RawAudio` (`pcm-s16`) or
  `CompressedAudio` (`opus`) topic with a publisher is subscribed to,
  converted to the speaker's rate and channels, and played. The subscription
  is dropped after 5 s with no audio. Other formats are dropped with a warning.

Echo cancellation is left to the speakerphone.

The node never exits on device errors. The mic topic exists from startup,
even with no device. Mic audio is published only while `mic_topic` has
subscribers. If the device is missing, fails or is unplugged, the node logs a
warning and tries to reopen it every 2 s.

## Run

```bash
rosdep install --from-paths src/test/jabra_speakerphone_ros --ignore-src -y
colcon build --packages-select jabra_speakerphone_ros
ros2 run jabra_speakerphone_ros speakerphone_node
```

The default topics match the ROS Portal agent configuration in
[`wakeword_agent.yaml`](../test_utilities/config/wakeword_agent.yaml).

| Parameter | Default | Description |
| --- | --- | --- |
| `device` | `""` | Part of the device name. Empty means the first USB device with a mic and a speaker, else the system default. |
| `mic_topic` | `/audio/microphone` | Topic for mic audio. |

The node logs the device, channels and sample rate it picked. For the Jabra
Speak 510 this is a 1 channel mic at 16 kHz and a 2 channel speaker at 48 kHz.

## Manual speaker and mic test

`audio_check` tests the speakerphone through the ROS graph only. It never
opens the audio device itself:

```text
audio_check ── tones, playback ──▶ /agent/speech ──────▶ speakerphone_node ──▶ speaker
audio_check ◀──── recording ────── /audio/microphone ◀── speakerphone_node ◀── mic
```

Run the node in one terminal and the check in another:

```bash
ros2 run jabra_speakerphone_ros speakerphone_node
ros2 run jabra_speakerphone_ros audio_check
```

| Step | Expected result |
| --- | --- |
| 1. 440 Hz tone for 1 s on the left channel | A medium-pitched tone from the left side. |
| 2. The same tone on the right channel | The same tone from the right side. |
| 3. Record 5 s, talk now | The log shows the mic rate, peak and RMS. It warns if the mic is silent. |
| 4. Play back the recording | You hear yourself at normal speed. |

If the pitch or the playback speed is wrong, the device is not using the
sample rate it reports. The command exits with 1 if it gets no mic audio
within 10 s (it says whether the node is missing or has no device), or if the
node does not subscribe to `speaker_topic` within 5 s. Set `-p seconds:=8.0`
to record longer. `mic_topic` must match the node's.

The Jabra Speak 510 speaker is stereo. A mono speaker plays both tones on its only channel.

## Troubleshooting

- **No device found, or the default device is used:** PulseAudio may hold the
  device for a few seconds after it plays sound. Wait and restart, or set `device`.
- **Mic is silent:** check the mute button on the speakerphone.
