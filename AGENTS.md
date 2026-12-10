# Agents in this repository

ROS 2 driver for Seyond LiDARs (package `seyond`), built on the vendored Seyond client SDK. ROS 2 only: ROS1/catkin support and rviz configs were removed on purpose, so don't add them back.

Org-wide rules (branches, Conventional Commits, PRs against `dev`, review) are in the [SyncAI Engineering Handbook](https://github.com/Syncrobotic/SyncAI-Docs-Handbook). This file only covers what is specific to this repo.

## Build

The SDK static libraries must be built first. `colcon build` fails without them.

```bash
cd third_party/inno_sdk/build && ./build_unix.sh && cd -   # produces third_party/inno_sdk/lib/*.a
source /opt/ros/humble/setup.bash
colcon build
```

Verified on ROS 2 Humble (arm64) with the `syncai-robot-base` image. To build without polluting the host checkout, mount the repo read-only, copy it into the container, and build there.

There are no unit tests. To check a change, build it, then load every launch file: `ros2 launch seyond <file> --print`.

## Layout

| Path | What |
|---|---|
| `include/seyond/` | Headers: SDK wrapper (`driver_lidar.h`), ROS adapter (`ROSNode`), point types, YAML parsing, multi-LiDAR fusion. Include them as `"seyond/<name>"` |
| `src/` | Implementations, plus the driver entry point `seyond_node.cc` |
| `tools/seyond_test.cc` | Diagnostics node (hz, stamp, packet size), installed as `seyond_test`. Not a unit test |
| `third_party/inno_sdk/` | **Vendored Seyond SDK. Don't edit.** Build artifacts are gitignored |
| `config/*.yaml` | Runtime config passed via `config_path` |
| `launch/*.launch.py` | ROS 2 launch files. Keep the `.launch.py` suffix |
| `doc/` | Usage docs, English + `_cn` Chinese pairs |

## Gotchas

- If `config_path` is set, the YAML file wins and every other ROS parameter is ignored.
- `third_party/inno_sdk/build/` holds two gitignored vendor scripts with hardcoded credentials (`download-sdk-release.py`, `oss_upload.py`). Never force-add them, and if the SDK folder moves, update `.gitignore` first.
- Keep function definitions out of headers in `include/`, unless they are defined inside the class. Put them in `src/`.
- Each config or launch file has to be listed in the `install(FILES ...)` block of `CMakeLists.txt`, or it won't be in `share/seyond`. Launch files load configs from `share/seyond/<name>.yaml`.
- The point type is selected at compile time with `POINT_TYPE` in `CMakeLists.txt` (`PointXYZIT` default, or `PointXYZI`).
- Runtime transform parameters are named `<lidar_name>_x` and so on, so `lidar_name` must be unique per LiDAR.
- The Docs come in English/Chinese pairs (`NN_name.md` and `NN_name_cn.md`). Update both together.
- `doc/09_*.md` uses CRLF line endings. Keep them.
