# 10_how_to_sync_time_with_ptp

雙雷達（或雷達與主機）的時間同步流程。

## 10.1 背景：為什麼需要 PTP

- driver **本身不做雷達之間的時間同步**。
- 點雲 `header.stamp` 取自封包內的 `ts_start_us`，每個點的 `timestamp` 也來自雷達時鐘，IMU（`/iv_imu1`、`/iv_imu2`）同理（見 `src/driver_lidar.cc`、`include/seyond/ros2_driver_adapter.hpp`）。
- 因此：
  - **沒有 PTP**：每顆雷達各用自己的時鐘，彼此對不上，也對不上主機的 ROS 時間。
  - **有 PTP**：主機當 PTP master，雷達當 slave，時間戳才可比較。
- `fusion_enable` 的多雷達融合只是用 `message_filters::ApproximateTime` 依時間戳配對，**不會校正時鐘**。

```mermaid
flowchart LR
  H[主機 ptp4l<br/>grand master] -->|IEEE 1588| L1[LIDAR1 172.168.1.10<br/>ptp_en=1]
  H -->|IEEE 1588| L2[LIDAR2 172.168.1.11<br/>ptp_en=1]
  L1 -->|UDP 點雲<br/>帶雷達時間戳| D[seyond_node]
  L2 -->|UDP 點雲<br/>帶雷達時間戳| D
```

## 10.2 前置條件

- 主機與雷達在同一網段，例如主機 `172.168.1.50/24`，雷達 `.10` / `.11`。
- 兩顆雷達 IP 已改成不同（出廠都是 `172.168.1.10`，改 IP 見用戶手冊 3.1 節）。
- 已取得 `innovusion_lidar_util`（在廠商 SDK `inno-lidar-sdk-release-client-sdk-3.103.11-{arm-,}public.tgz` 的 `apps/tools/lidar_util/` 下）：

```bash
export UTIL=~/seyond_sdk/apps/tools/lidar_util/innovusion_lidar_util
```

以下以接雷達的網卡 `eno1` 為例，請用 `ip a` 換成實際網卡名稱。

## 10.3 主機端：設定 PTP master

### 1. 安裝與確認時間戳能力

```bash
sudo apt install -y linuxptp
ethtool -T eno1
```

- 有 `software-transmit` / `software-receive`：可用軟體時間戳（**廠商推薦**，下面採用此方式）。
- 若要用硬體時間戳，需另外設定 `phc2sys`，請參考廠商《PTP gPTP 时间同步操作文档》1.3 節。

### 2. 建立 systemd service

Ubuntu 22.04 的 `linuxptp` 不一定附 `ptp4l@.service`，需要自己建立：

```bash
sudo tee /etc/systemd/system/ptp4l@.service >/dev/null <<'EOF'
[Unit]
Description=Precision Time Protocol (PTP) service for %I
After=sys-subsystem-net-devices-%i.device

[Service]
Type=simple
ExecStart=/usr/sbin/ptp4l -i %I -E -S -m

[Install]
WantedBy=multi-user.target
EOF

sudo systemctl daemon-reload
sudo systemctl enable --now ptp4l@eno1.service
```

參數說明：`-i` 網卡、`-E` E2E 延遲量測、`-S` 軟體時間戳（以系統時間為 master，雷達時間即等於 ROS 時間）、`-m` 印出 log。

> [!WARNING]
> 舊版整合文件使用 `ptp4l -f /etc/linuxptp/ptp4l.conf -i %I -E`，**沒有 `-S`**，預設會用網卡硬體時鐘（PHC）。若沒有另外跑 `phc2sys` 讓 PHC 跟上系統時間，雷達時間戳可能和 ROS 時間對不上。

### 3. 確認主機已成為 grand master

```bash
systemctl status ptp4l@eno1.service
journalctl -u ptp4l@eno1 -b | grep -i "grand master"
# 應看到：assuming the grand master role
```

## 10.4 雷達端：開啟 PTP（兩顆都要）

```bash
for ip in 172.168.1.10 172.168.1.11; do
  $UTIL $ip set_config time ptp_en 1            # 開啟 PTP
  $UTIL $ip set_config time ptp_automotive 0    # 0 = PTP，1 = gPTP
  echo "set_i_config frame_sync enable 0" | nc $ip 8002
  echo "reboot 1" | nc $ip 8002                 # 設定後需重開
done
```

- 雷達重開約需 7–13 秒才會開始送資料。
- 查詢目前 `frame_sync` 設定：`echo "get_i_config frame_sync enable" | nc <ip> 8002`。
- `frame_sync enable 0` 沿用前人雙雷達設定，原因未記錄於文件。關閉後兩顆雷達各自掃描，幀起點不對齊。

## 10.5 驗證同步

由下往上檢查，**第 4 步（點雲時間戳）是最終判斷依據**。

### 1. PTP 封包是否有交換

```bash
sudo tcpdump -i eno1 -n 'udp port 319 or udp port 320'
```

| 看到 | 代表 |
|---|---|
| 主機送 `Sync` / `Follow_Up`，雷達有回 `Delay_Req` | 正常，雙方在交換 PTP 封包 |
| 只有主機送 `Sync`，雷達沒回 | 雷達端 PTP 未開：檢查 `ptp_en`、`ptp_automotive`，並重開雷達 |
| 完全沒有封包 | 主機 `ptp4l` 沒跑或綁錯網卡 |

### 2. pmc 查詢 offset（ns 級）

```bash
sudo pmc -u -b 1 'get time_status_np'
```

若雷達有回應管理訊息，會列出各 slave：`master_offset` 應很小且穩定，`gmPresent` 為 `true`，`gmIdentity` 為主機網卡 MAC。

### 3. clockdiff（ms 級，選用）

```bash
sudo apt install -y iputils-clockdiff
sudo clockdiff -o1 172.168.1.10
sudo clockdiff -o1 172.168.1.11
```

- 原理：用 ICMP Timestamp 量對方系統時鐘與本機的差，與 PTP 無關，精度 ms。
- 輸出 `delta=Xms/Yms`：有同步時應接近 0 ms。
- 時間戳以「UTC 當天午夜起的毫秒數」計，`delta` 是對一天取餘數的值。
- 只要量測成功一定會印 `delta`。若出現一串 `.` 後顯示 `is down`，代表對方不回 ICMP timestamp：
  - `ping` 不通 → 網路或雷達問題。
  - `ping` 通 → 雷達不回 ICMP timestamp，**此工具無法使用**，改用第 1、4 步。

### 4. 點雲時間戳（最終判斷）

啟動雙雷達 driver：

```bash
ros2 launch seyond start_2lidar.launch.py
```

另開終端機（需先 `source`），執行以下 `check_sync.py`。topic 在 robot 的 namespace 下，執行時帶上同一個 namespace：`python3 check_sync.py --ros-args -r __ns:=/robot01`。

```python
# check_sync.py
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2

class Check(Node):
    def __init__(self):
        super().__init__('lidar_sync_check')
        self.last = {}
        for t in ('iv_points1', 'iv_points2'):
            self.create_subscription(PointCloud2, t, lambda m, t=t: self.cb(t, m), qos_profile_sensor_data)

    def cb(self, topic, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        now = self.get_clock().now().nanoseconds * 1e-9
        self.last[topic] = stamp
        line = f'{topic}: age={(now - stamp) * 1000:7.1f} ms'
        if len(self.last) == 2:
            line += f' | 1-2 diff={(self.last["iv_points1"] - self.last["iv_points2"]) * 1000:7.1f} ms'
        print(line)

rclpy.init()
rclpy.spin(Check())
```

| 數值 | 有同步 | 沒同步 |
|---|---|---|
| `age`（主機時間 − 時間戳） | 兩顆都穩定在約 100–200 ms（幀頭時間 + 一幀長度 + 傳輸延遲） | 差幾小時、幾年，或持續漂移 |
| `1-2 diff` | ±100 ms 內且**不隨時間漂移** | 很大，或往同方向持續漂移 |

> [!NOTE]
> 因為 `frame_sync` 關閉，兩顆掃描相位不對齊，`1-2 diff` 不會是 0，而是一幀（100 ms）內的固定相位差。重點是**穩定、不漂移**。

反向測試（選用）：`sudo systemctl stop ptp4l@eno1` 後觀察數分鐘，`age` 應開始漂移；重新 start 後應收斂。

## 10.6 常見問題

| 症狀 | 原因 / 處理 |
|---|---|
| `Unit file ptp4l@eno1.service does not exist` | 系統沒附模板，照 10.3 第 2 步自己建立 |
| `clockdiff` 的 `delta` 為數小時，且每次量都不同 | 雷達時鐘自己在跑（重開後被重置），PTP 未生效 → 照 10.5 第 1 步用 tcpdump 查是哪一端 |
| `clockdiff` 顯示 `is down` 但 `ping` 通 | 雷達不回 ICMP timestamp，改用 tcpdump + `check_sync.py` |
| 主機重開後失去同步 | 確認 `ptp4l@eno1` 有 `enable`，且網卡 IP 有自動套用（`ip a show eno1`） |
| `ptp4l` 用 `-S` 啟動失敗 | 網卡不支援軟體時間戳，改用硬體時間戳 + `phc2sys`（廠商文件 1.3 節） |

## 10.7 參考資料

- 廠商《PTP gPTP 时间同步操作文档_CN_V1.3.pdf》
- 《Seyond hummingbird LiDAR Technical Specifications and Dual-LiDAR System Integration Guide.pdf》
- 《Seyond_Hummingbird D1-R 激光雷达_用户手册_V2.0》3.1 修改雷达 IP
