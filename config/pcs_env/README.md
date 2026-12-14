# The lidars' own PCS_ENV

What `config_2.yaml`'s two lidars on robot01 hold in their `PCS_ENV`, read back
from each lidar. The driver does not read these files. The lidar does, at boot.

Both lidars send UDP **unicast** to the host (`UDP_IP=172.168.1.100`), on a port
of their own: seyond1 on 8010, seyond2 on 8011. Unicast needs one port per lidar,
because only one socket gets a unicast packet sent to a port two sockets share.

When both sent to the multicast group `239.0.0.91:8010`, each lidar held its point
and status packets back for 0.5–1.7 s at a time. The IMU, which rides in the status
packets, arrived at ~56 Hz in place of ~200 Hz (robot01, 2026-12-14).

Write one to a lidar (the Seyond SDK's `innovusion_lidar_util`), then reboot it:

```bash
innovusion_lidar_util 172.168.1.11 upload_internal_file PCS_ENV ./seyond2.PCS_ENV
innovusion_lidar_util 172.168.1.11 soft_reboot
curl -s "http://172.168.1.11:8010/command/?get_udp_ports_ip"   # 8011,8011,8011,172.168.1.100,...
```

`download_internal_file PCS_ENV <file>` reads one back. To go back to multicast,
set `UDP_IP=239.0.0.91` and the ports to 8010.
