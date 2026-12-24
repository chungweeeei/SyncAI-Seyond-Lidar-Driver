/**********************************************************************************************************************
Copyright (c) 2024 Seyond
All rights reserved

By downloading, copying, installing or using the software you agree to this license. If you do not agree to this
license, do not download, install, copy or use the software.

License Agreement
For Seyond LiDAR SDK Library
(2-clause BSD License)

Redistribution and use in source and binary forms, with or without modification, are permitted provided that the
following conditions are met:

1. Redistributions of source code must retain the above copyright notice, this list of conditions and the following
disclaimer.

2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the following
disclaimer in the documentation and/or other materials provided with the distribution.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES,
INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE
USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
**********************************************************************************************************************/

#pragma once
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/time_synchronizer.h>
#include <pcl_conversions/pcl_conversions.h>

#include <memory>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "seyond/point_types.h"
#include "seyond/driver_lidar.h"

namespace seyond {

using SyncPolicy2 =
    message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::PointCloud2, sensor_msgs::msg::PointCloud2>;
using SyncPolicy3 =
    message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::PointCloud2, sensor_msgs::msg::PointCloud2,
                                                    sensor_msgs::msg::PointCloud2>;
using SyncPolicy4 =
    message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::PointCloud2, sensor_msgs::msg::PointCloud2,
                                                    sensor_msgs::msg::PointCloud2, sensor_msgs::msg::PointCloud2>;
using SyncPolicy5 =
    message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::PointCloud2, sensor_msgs::msg::PointCloud2,
                                                    sensor_msgs::msg::PointCloud2, sensor_msgs::msg::PointCloud2,
                                                    sensor_msgs::msg::PointCloud2>;
class MultiFusion {
 private:
  uint32_t lidar_num_;
  std::shared_ptr<rclcpp::Node> node_ptr_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr fusion_frame_pub_;
  std::vector<std::shared_ptr<message_filters::Subscriber<sensor_msgs::msg::PointCloud2>>> lidar_subs_;
  std::shared_ptr<message_filters::Synchronizer<SyncPolicy2>> sync_2_;
  std::shared_ptr<message_filters::Synchronizer<SyncPolicy3>> sync_3_;
  std::shared_ptr<message_filters::Synchronizer<SyncPolicy4>> sync_4_;
  std::shared_ptr<message_filters::Synchronizer<SyncPolicy5>> sync_5_;
  std::string frame_id_;
  uint32_t stride_{1};
  // Per lidar: its extrinsic, applied here only when frame_id_ is set and the driver has not applied it.
  std::vector<Eigen::Matrix4f> transforms_;
  std::vector<bool> apply_transform_;

  void merge_and_publish(const std::vector<sensor_msgs::msg::PointCloud2::ConstSharedPtr>& clouds);

 public:
  explicit MultiFusion(std::shared_ptr<rclcpp::Node> node_ptr, std::vector<seyond::LidarConfig> lidar_configs,
                       seyond::CommonConfig common_config);
  ~MultiFusion();

  void callback_2(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud1_msg,
                  const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud2_msg);
  void callback_3(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud1_msg,
                  const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud2_msg,
                  const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud3_msg);
  void callback_4(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud1_msg,
                  const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud2_msg,
                  const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud3_msg,
                  const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud4_msg);
  void callback_5(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud1_msg,
                  const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud2_msg,
                  const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud3_msg,
                  const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud4_msg,
                  const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud5_msg);
};

}  // namespace seyond
