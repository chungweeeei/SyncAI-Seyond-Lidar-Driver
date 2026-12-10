# 01_how_to_connect_live_lidar_cn

## 1.1 launch文件介绍

```
start.launch.py              // 支持命令行参数
start_with_config.launch.py  // 不支持命令行参数，使用config.yaml启动
start_sync_2lidar.launch.py  // 使用config_2.yaml启动两台雷达
```

## 1.2 使用config.yaml连接雷达

1. 新建一个yaml文件或者使用安装的config.yaml文件，根据需要修改或写入相应配置

```yaml
common:
  log_level: info                                     #Log level: info, warn, error
lidars:
  - lidar:
      frame_topic: /iv_points                         #Frame topic

      lidar_name: seyond                              #Lidar name
      lidar_ip: 172.168.1.10                          #Lidar ip
      port: 8010                                      #Lidar port
      udp_port: 8010                                  #Udp port, if < 0, use tcp

  - lidar:
      frame_topic: /iv_points1                        #Frame topic

      lidar_name: seyond1                             #Lidar name
      lidar_ip: 172.168.1.11                          #Lidar ip
      port: 8011                                      #Lidar port
      udp_port: 8011                                  #Udp port, if < 0, use tcp
```

2. 启动

```bash
ros2 launch seyond start_with_config.launch.py
ros2 launch seyond start.launch.py config_path:=<config_file_path>
```

## 1.3 使用命令行参数启动（仅支持单雷达）

```bash
ros2 launch seyond start.launch.py lidar_ip:=172.168.1.10 udp_port:=8010
```
