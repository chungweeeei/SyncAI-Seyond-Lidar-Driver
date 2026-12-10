# 04_how_to_record_data

## 4.1 Related Parameters

**packet_mode**: Enable packet_topic to publish packet data.

**aggregate_num**(optional): Controls the frequency of packet publishing when packet_mode is enabled.

- Frequency：Publish after accumulating a specified number of packets.
- A smaller value increases the publishing frequency. Due to QoS being set to Best effort during recording, the recording may be incomplete.

**replay_rosbag**: Enable to replay packet data for parsing recorded packets.

## 4.2 Record

```bash
// record packet bag
ros2 bag record /iv_packets
// record pointcloud
ros2 bag record /iv_points
```

## 4.3 Replay

```bash
// replay packet bag
ros2 bag play <packet_rosbag> -l
// enable the driver to parse packet
ros2 launch seyond start.launch.py replay_rosbag:=true
```
