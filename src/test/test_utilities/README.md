# Test Utilities

Support launch files and scripts for manual ROS Portal testing and integration
fixtures. These are not part of ROS Portal package itself.

## Service stub

[`launch/stubs/server_stub.launch.py`](./launch/stubs/server_stub.launch.py) is a
standalone launch file that starts inline `std_srvs/srv/SetBool` and
`std_srvs/srv/Trigger` servers:

| Service | Type | Behavior |
| --- | --- | --- |
| `/test/set_bool` | `std_srvs/srv/SetBool` | Stores `request.data` and echoes it into `success` / `message` |
| `/test/get_bool` | `std_srvs/srv/Trigger` | Returns `message: "state is: <last set_bool value>"` |

Launch it on the remote side of a two-ROS-Portal-node setup:

```bash
ros2 launch test_utilities server_stub.launch.py
```

Service names can be overridden with launch arguments `service_name` and
`get_service_name`.

### Remote `ros2 service call` examples

**Set state on the remote side**:

```bash
ros2 service call /ros_portal/ros2_service_call \
  ros_portal_msgs/srv/Ros2ServiceCall \
  "{participant_id: 'ros-portal-b', service: '/test/set_bool', msg_type: 'std_srvs/srv/SetBool', payload: '{data: true}'}"
```

On success, `output` contains YAML similar to native `ros2 service call`:

```yaml
success: true
message: enabled
```

**Read state back:**

```bash
ros2 service call /ros_portal/ros2_service_call \
  ros_portal_msgs/srv/Ros2ServiceCall \
  "{participant_id: 'ros-portal-b', service: '/test/get_bool', msg_type: 'std_srvs/srv/Trigger', payload: '{}'}"
```

Expected `output`:

```yaml
success: true
message: 'state is: True'
```

See [ROS2 CLI calls](../../../docs/ros2_cli_calls.md) for the
full `ros2 service call` proxy reference.

## Microphone publisher

[`scripts/microphone_publisher.py`](./scripts/microphone_publisher.py) reads
16 kHz mono `s16le` PCM from a FIFO and publishes it as
`foxglove_msgs/msg/RawAudio`. A FIFO is a named pipe in the file system.
ffmpeg on the macOS host captures the microphone and writes to the FIFO in the
container.

```bash
# In the container:
mkfifo /tmp/mic.pcm
ros2 run test_utilities microphone_publisher.py
# On the macOS host:
ffmpeg -nostdin -f avfoundation -i :default -ac 1 -ar 16000 -f s16le - \
  | docker exec -i <container> sh -c 'cat > /tmp/mic.pcm'
```

| Parameter | Default | Description |
| --- | --- | --- |
| `pcm_path` | `/tmp/mic.pcm` | The FIFO that ffmpeg writes to. |
| `topic` | `/audio/microphone` | Output topic. |

The node stops when ffmpeg stops.

To send the audio to LiveKit, add the topic to the ROS Portal configuration
as an `out` or `bidirectional` topic. See [Audio tracks](../../../docs/configuration.md#audio-tracks).
