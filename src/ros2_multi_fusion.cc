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

#include "seyond/ros2_multi_fusion.hpp"

#include <algorithm>

namespace seyond {

// ApproximateTime holds a matched pair until the next message proves no closer match can come: a
// whole sweep (~100 ms) on every fused cloud. Told how far apart one lidar's clouds are at least, it
// publishes the pair as soon as it is in. Must stay under a sweep and over twice the lidars' offset.
static const rclcpp::Duration kMinCloudInterval = rclcpp::Duration::from_seconds(0.05);

template <typename Sync>
static void set_min_cloud_interval(Sync& sync, uint32_t lidar_num) {
  for (uint32_t i = 0; i < lidar_num; ++i) {
    sync.setInterMessageLowerBound(i, kMinCloudInterval);
  }
}

MultiFusion::MultiFusion(std::shared_ptr<rclcpp::Node> node_ptr, std::vector<seyond::LidarConfig> lidar_configs,
                         seyond::CommonConfig common_config) {
  node_ptr_ = node_ptr;
  lidar_num_ = lidar_configs.size();

  rclcpp::QoS qos(rclcpp::KeepLast(10));
  qos.reliable();
  fusion_frame_pub_ = node_ptr_->create_publisher<sensor_msgs::msg::PointCloud2>(common_config.fusion_topic, qos);

  if (lidar_num_ < 2 || lidar_num_ > 5) {
    RCLCPP_ERROR(node_ptr_->get_logger(), "Invalid lidar_num: %u", lidar_num_);
    return;
  }

  frame_id_ = common_config.fusion_frame_id;
  if (common_config.fusion_stride < 1) {
    RCLCPP_WARN(node_ptr_->get_logger(), "fusion_stride 0 is not valid, keeping every point (1)");
  }
  stride_ = std::max<uint32_t>(common_config.fusion_stride, 1);
  for (const auto& config : lidar_configs) {
    transforms_.push_back(make_transform(config));
    apply_transform_.push_back(!frame_id_.empty() && !config.transform_enable);
  }

  lidar_subs_.resize(lidar_num_);
  for (uint32_t i = 0; i < lidar_num_; ++i) {
    lidar_subs_[i] = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::PointCloud2>>(
        node_ptr_, lidar_configs[i].frame_topic);
  }

  switch (lidar_num_) {
    case 2:
      sync_2_ = std::make_shared<message_filters::Synchronizer<SyncPolicy2>>(SyncPolicy2(20), *lidar_subs_[0],
                                                                           *lidar_subs_[1]);
      set_min_cloud_interval(*sync_2_, lidar_num_);
      sync_2_->registerCallback(
          std::bind(&MultiFusion::callback_2, this, std::placeholders::_1, std::placeholders::_2));
      break;
    case 3:
      sync_3_ = std::make_shared<message_filters::Synchronizer<SyncPolicy3>>(SyncPolicy3(20), *lidar_subs_[0],
                                                                            *lidar_subs_[1], *lidar_subs_[2]);
      set_min_cloud_interval(*sync_3_, lidar_num_);
      sync_3_->registerCallback(std::bind(&MultiFusion::callback_3, this, std::placeholders::_1, std::placeholders::_2,
                                         std::placeholders::_3));
      break;
    case 4:
      sync_4_ = std::make_shared<message_filters::Synchronizer<SyncPolicy4>>(
          SyncPolicy4(20), *lidar_subs_[0], *lidar_subs_[1], *lidar_subs_[2], *lidar_subs_[3]);
      set_min_cloud_interval(*sync_4_, lidar_num_);
      sync_4_->registerCallback(std::bind(&MultiFusion::callback_4, this, std::placeholders::_1, std::placeholders::_2,
                                         std::placeholders::_3, std::placeholders::_4));
      break;
    case 5:
      sync_5_ = std::make_shared<message_filters::Synchronizer<SyncPolicy5>>(
          SyncPolicy5(20), *lidar_subs_[0], *lidar_subs_[1], *lidar_subs_[2], *lidar_subs_[3], *lidar_subs_[4]);
      set_min_cloud_interval(*sync_5_, lidar_num_);
      sync_5_->registerCallback(std::bind(&MultiFusion::callback_5, this, std::placeholders::_1, std::placeholders::_2,
                                         std::placeholders::_3, std::placeholders::_4, std::placeholders::_5));
      break;
  }
}

MultiFusion::~MultiFusion() {
}

void MultiFusion::merge_and_publish(const std::vector<sensor_msgs::msg::PointCloud2::ConstSharedPtr>& clouds) {
  pcl::PointCloud<SeyondPoint> merged_cloud, cloud;
  for (size_t i = 0; i < clouds.size(); ++i) {
    pcl::fromROSMsg(*clouds[i], cloud);
    if (apply_transform_[i]) {
      pcl::transformPointCloud(cloud, cloud, transforms_[i]);
    }
    merged_cloud += cloud;
  }
  if (stride_ > 1) {
    // By the index in the merged cloud, not per lidar: a consumer's own decimation of the full
    // cloud (Point-LIO's lidar_filter_num) then keeps the same points as stride * the rest.
    size_t kept = 0;
    for (size_t i = 0; i < merged_cloud.size(); i += stride_) {
      merged_cloud.points[kept++] = merged_cloud.points[i];
    }
    merged_cloud.resize(kept);
  }
  sensor_msgs::msg::PointCloud2 merged_cloud_msg;
  pcl::toROSMsg(merged_cloud, merged_cloud_msg);
  merged_cloud_msg.header = clouds[0]->header;
  if (!frame_id_.empty()) {
    merged_cloud_msg.header.frame_id = frame_id_;
  }
  fusion_frame_pub_->publish(merged_cloud_msg);
}

void MultiFusion::callback_2(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud1_msg,
                             const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud2_msg) {
  merge_and_publish({cloud1_msg, cloud2_msg});
}

void MultiFusion::callback_3(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud1_msg,
                             const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud2_msg,
                             const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud3_msg) {
  merge_and_publish({cloud1_msg, cloud2_msg, cloud3_msg});
}

void MultiFusion::callback_4(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud1_msg,
                             const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud2_msg,
                             const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud3_msg,
                             const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud4_msg) {
  merge_and_publish({cloud1_msg, cloud2_msg, cloud3_msg, cloud4_msg});
}

void MultiFusion::callback_5(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud1_msg,
                             const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud2_msg,
                             const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud3_msg,
                             const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud4_msg,
                             const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud5_msg) {
  merge_and_publish({cloud1_msg, cloud2_msg, cloud3_msg, cloud4_msg, cloud5_msg});
}

}  // namespace seyond
