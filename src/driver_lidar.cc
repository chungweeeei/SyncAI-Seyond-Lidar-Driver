/**********************************************************************************************************************
Copyright (c) 2023 Seyond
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

#include "seyond/driver_lidar.h"

#include <assert.h>

#include <thread>
#include <utility>

#include "sdk_common/inno_lidar_api.h"
#include "sdk_common/inno_lidar_other_api.h"
#include "sdk_common/inno_lidar_packet_utils.h"

constexpr uint64_t KBUF_SIZE = 1024 * 1024 * 10;
constexpr double us_in_second_c = 1000000.0;
constexpr double ten_us_in_second_c = 100000.0;

namespace seyond {

std::function<void(int, const char*, const char*)> DriverLidar::ros_log_cb_s_ = nullptr;

// The range a lidar that reads `offset + offset_near / range` too long should have reported.
static constexpr double corrected_range(double range, double offset, double offset_near) {
  return range - offset - offset_near / range;
}
static_assert(corrected_range(2.0, 0.0, 0.0) == 2.0, "no offset leaves the range alone");
static_assert(corrected_range(2.0, 0.03, 0.05) > 1.9449 && corrected_range(2.0, 0.03, 0.05) < 1.9451,
              "2 m read 3 cm + 5 cm.m / 2 m = 5.5 cm too long");

static void coordinate_transfer(SeyondPoint *point, int32_t coordinate_mode, float x, float y, float z) {
  switch (coordinate_mode) {
    case 0:
      point->x = x;  // up
      point->y = y;  // right
      point->z = z;  // forward
      break;
    case 1:
      point->x = y;  // right
      point->y = z;  // forward
      point->z = x;  // up
      break;
    case 2:
      point->x = y;  // right
      point->y = x;  // up
      point->z = z;  // forward
      break;
    case 3:
      point->x = z;   // forward
      point->y = -y;  // -right
      point->z = x;   // up
      break;
    case 4:
      point->x = z;  // forward
      point->y = x;  // up
      point->z = y;  // right
      break;
    default:
      // default
      point->x = x;  // up
      point->y = y;  // right
      point->z = z;  // forward
      break;
  }
}

static void coordinate_imu(std::vector<float>& imu_data, int32_t coordinate_mode) {
  if (imu_data.size() < 6) {
    return;
  }
  float tmp;
  switch (coordinate_mode) {
    case 0:
        break;
      case 1:
        tmp = imu_data[0];
        imu_data[0] = imu_data[1];
        imu_data[1] = imu_data[2];
        imu_data[2] = tmp;
        tmp = imu_data[3];
        imu_data[3] = imu_data[4];
        imu_data[4] = imu_data[5];
        imu_data[5] = tmp;
        break;
      case 2:
        tmp = imu_data[0];
        imu_data[0] = imu_data[1];
        imu_data[1] = tmp;
        tmp = imu_data[3];
        imu_data[3] = imu_data[4];
        imu_data[4] = tmp;
        break;
      case 3:
        tmp = imu_data[0];
        imu_data[0] = imu_data[2];
        imu_data[1] = -imu_data[1];
        imu_data[2] = tmp;
        tmp = imu_data[3];
        imu_data[3] = imu_data[5];
        imu_data[4] = -imu_data[4];
        imu_data[5] = tmp;
        break;
      case 4:
        tmp = imu_data[0];
        imu_data[0] = imu_data[2];
        imu_data[2] = imu_data[1];
        imu_data[1] = tmp;
        tmp = imu_data[3];
        imu_data[3] = imu_data[5];
        imu_data[5] = imu_data[4];
        imu_data[4] = tmp;
        break;
      default:
        break;
  }
}

DriverLidar::DriverLidar(const LidarConfig& lidar_config) {
  param_ = lidar_config;
  replay_rosbag_flag_ = lidar_config.replay_rosbag;
  packet_mode_ = lidar_config.packet_mode;

  lidar_name_ = lidar_config.lidar_name;
  lidar_ip_ = lidar_config.lidar_ip;
  lidar_port_ = lidar_config.port;
  udp_port_ = lidar_config.udp_port;
  reflectance_mode_ = lidar_config.reflectance_mode;
  multiple_return_ = lidar_config.multiple_return;

  continue_live_ = lidar_config.continue_live;

  inno_pc_file_ = lidar_config.inno_pc_file;
  pcap_file_ = lidar_config.pcap_file;
  packet_rate_ = lidar_config.packet_rate;
  file_rewind_ = lidar_config.file_rewind;
  hv_table_file_ = lidar_config.hv_table_file;

  max_range_ = lidar_config.max_range;
  min_range_ = lidar_config.min_range;
  min_intensity_ = lidar_config.min_intensity;
  range_offset_ = lidar_config.range_offset;
  range_offset_near_ = lidar_config.range_offset_near;
  name_value_pairs_ = lidar_config.name_value_pairs;
  coordinate_mode_ = lidar_config.coordinate_mode;

  transform_enable_ = lidar_config.transform_enable;
  x_ = lidar_config.x;
  y_ = lidar_config.y;
  z_ = lidar_config.z;
  pitch_ = lidar_config.pitch;
  yaw_ = lidar_config.yaw;
  roll_ = lidar_config.roll;
  transform_matrix_ = lidar_config.transform_matrix;
  init_transform_matrix();
  input_parameter_check();

  if (hv_table_file_.size() > 0) {
    std::ifstream ifs(hv_table_file_, std::ios::binary);
    if (ifs.is_open()) {
      ifs.seekg(0, std::ios::end);
      std::streamsize table_size = ifs.tellg();
      ifs.seekg(0, std::ios::beg);
      anglehv_table_.resize(table_size);
      ifs.read(anglehv_table_.data(), table_size);
      ifs.close();
      if (anglehv_table_.size() > 0) {
        anglehv_table_init_ = true;
      } else {
        inno_log_error("hv_table_file is empty");
      }
    } else {
      inno_log_error("cannot open %s", hv_table_file_.c_str());
    }
  }

  data_buffer.resize(KBUF_SIZE);
  pcl_pc_ptr = pcl::PointCloud<SeyondPoint>::Ptr(new pcl::PointCloud<SeyondPoint>());
}

DriverLidar::~DriverLidar() {
  stop_lidar();  // make sure that lidar_handle_ has been closed
  data_buffer.clear();
}

Eigen::Matrix4f make_transform(const LidarConfig& config) {
  Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
  if (!config.transform_matrix.empty()) {
    std::istringstream iss(config.transform_matrix);
    float m[16];
    char comma;
    for (int i = 0; i < 16; i++) {
      iss >> m[i] >> comma;
    }
    T << m[0], m[1], m[2], m[3], m[4], m[5], m[6], m[7], m[8], m[9], m[10], m[11], m[12], m[13], m[14], m[15];
    return T;
  }
  double yaw = config.yaw, pitch = config.pitch, roll = config.roll;
  // Angles beyond +-2pi are read as degrees, as the driver always has.
  if (std::abs(yaw) > 2 * M_PI || std::abs(pitch) > 2 * M_PI || std::abs(roll) > 2 * M_PI) {
    yaw *= M_PI / 180;
    pitch *= M_PI / 180;
    roll *= M_PI / 180;
  }
  T.block<3, 3>(0, 0) = (Eigen::AngleAxisf(yaw, Eigen::Vector3f::UnitZ()) *
                         Eigen::AngleAxisf(pitch, Eigen::Vector3f::UnitY()) *
                         Eigen::AngleAxisf(roll, Eigen::Vector3f::UnitX())).toRotationMatrix();
  T.block<3, 1>(0, 3) = Eigen::Vector3f(config.x, config.y, config.z);
  return T;
}

void DriverLidar::init_transform_matrix() {
  LidarConfig config;
  config.x = x_;
  config.y = y_;
  config.z = z_;
  config.yaw = yaw_;
  config.pitch = pitch_;
  config.roll = roll_;
  config.transform_matrix = transform_matrix_;
  T_2_0_ = make_transform(config);
  const Eigen::Matrix4f& m = T_2_0_;
  inno_log_info(
      "%s: transformation matrix:\n %.3f %.3f %.3f %.3f\n %.3f %.3f %.3f %.3f\n %.3f %.3f %.3f %.3f\n %.3f %.3f "
      "%.3f %.3f",
      lidar_name_.c_str(), m(0, 0), m(0, 1), m(0, 2), m(0, 3), m(1, 0), m(1, 1), m(1, 2), m(1, 3), m(2, 0), m(2, 1),
      m(2, 2), m(2, 3), m(3, 0), m(3, 1), m(3, 2), m(3, 3));
}

int32_t DriverLidar::lidar_data_callback_s(int32_t handle, void *ctx, const InnoDataPacket *pkt) {
  DriverLidar *context = reinterpret_cast<DriverLidar *>(ctx);
  assert(handle == context->lidar_handle_);
  return context->lidar_data_callback(pkt);
}

void DriverLidar::lidar_message_callback_s(int32_t handle, void *ctx, uint32_t from_remote, enum InnoMessageLevel level,
                                           enum InnoMessageCode code, const char *error_message) {
  DriverLidar *context = reinterpret_cast<DriverLidar *>(ctx);
  assert(handle == context->lidar_handle_);
  context->lidar_message_callback(from_remote, level, code, error_message);
}

int32_t DriverLidar::lidar_status_callback_s(int32_t handle, void *ctx, const InnoStatusPacket *pkt) {
  DriverLidar *context = reinterpret_cast<DriverLidar *>(ctx);
  assert(handle == context->lidar_handle_);
  return context->lidar_status_callback(pkt);
}

void DriverLidar::init_log_s(std::string &log_limit,
                             const std::function<void(int32_t, const char *, const char *)> &callback) {
  InnoLogLevel log_level_;
  DriverLidar::ros_log_cb_s_ = callback;
  if (log_limit.compare("info") == 0) {
    log_level_ = INNO_LOG_LEVEL_INFO;
  } else if (log_limit.compare("warn") == 0) {
    log_level_ = INNO_LOG_LEVEL_WARNING;
  } else if (log_limit.compare("error") == 0) {
    log_level_ = INNO_LOG_LEVEL_ERROR;
  } else {
    log_level_ = INNO_LOG_LEVEL_INFO;
  }
  inno_lidar_set_log_level(log_level_);
  inno_lidar_set_logs(-1, -1, NULL, 0, 0, lidar_log_callback_s, NULL, NULL, 0, 0, 1);
}

void DriverLidar::lidar_log_callback_s(void *ctx, enum InnoLogLevel level, const char *header1, const char *header2,
                                       const char *msg) {
  DriverLidar::ros_log_cb_s_(static_cast<int32_t>(level), header2, msg);
}

void DriverLidar::start_lidar() {
  bool ret = false;
  if (lidar_handle_ > 0) {
    inno_log_error("lidar_handle_ should <= 0");
    return;
  }

  if (replay_rosbag_flag_) {
    // packet rosbag replay
    inno_log_info("waiting for rosbag to replay...");
    return;
  }

  if (!setup_lidar()) {
    inno_log_error("%s, setup_lidar failed!", lidar_name_.c_str());
    return;
  }

  is_running_ = true;
  start_check_datacallback_thread();
}

void DriverLidar::stop_lidar() {
  // join the watchdog thread first: it calls inno_lidar_start(), which must not race with stop/close below
  {
    // set under the mutex so a thread about to wait cannot miss the notification
    std::lock_guard<std::mutex> lock(running_mutex_);
    is_running_ = false;
  }
  running_cv_.notify_all();
  if (check_datacallback_thread_.joinable()) {
    check_datacallback_thread_.join();
  }
  close_lidar();
}

void DriverLidar::close_lidar() {
  if (lidar_handle_ > 0) {
    (void)inno_lidar_stop(lidar_handle_);
    (void)inno_lidar_close(lidar_handle_);
  }
  current_frame_id_ = -1;
  lidar_handle_ = -1;
  pcl_pc_ptr->clear();  // a half-received frame must not leak into the first one after a reconnect
}

int32_t DriverLidar::lidar_set_roi(double horz_angle, double vert_angle) {
  int32_t ret = 0;
  if (lidar_handle_ < 0) {
    inno_log_error("lidar has not been initialized");
    return -1;
  }

  ret = inno_lidar_set_roi(lidar_handle_, horz_angle, vert_angle);
  if (ret != 0) {
    inno_log_error("roi set failed");
    return ret;
  }

  return 0;
}

bool DriverLidar::setup_lidar() {
  if (pcap_file_.size() > 0) {
    // pcap replay
    if (udp_port_ < 0) {
      inno_log_error("pcap playback mode, udp_port should be set!");
      return false;
    }

    if (pcap_playback_process() != 0) {
      return false;
    }
  } else if (inno_pc_file_.size() > 0) {
    // inno pc replay
    if (inno_pc_playback_process() != 0) {
      return false;
    }
  } else {
    // live
    if (lidar_live_process() != 0) {
      return false;
    }
  }

  // set lidar parameters
  if (lidar_parameter_set() != 0) {
    return false;
  }

  return true;
}

int32_t DriverLidar::lidar_parameter_set() {
  int32_t ret = 0;
  ret = set_config_name_value();
  if (ret != 0) {
    inno_log_warning("%s, set config name failed", lidar_name_.c_str());
  }

  ret = inno_lidar_set_callbacks(lidar_handle_, lidar_message_callback_s, lidar_data_callback_s,
                                 lidar_status_callback_s, NULL, this);
  if (ret != 0) {
    inno_log_error("%s, inno_lidar_set_callbacks failed!, ret: %d", lidar_name_.c_str(), ret);
    return ret;
  }

  return 0;
}

int32_t DriverLidar::lidar_live_process() {
  enum InnoLidarProtocol protocol_;
  // setup read from live
  uint16_t tmp_udp_port = 0;
  if (udp_port_ >= 0) {
    protocol_ = INNO_LIDAR_PROTOCOL_PCS_UDP;
    tmp_udp_port = udp_port_;
  } else {
    protocol_ = INNO_LIDAR_PROTOCOL_PCS_TCP;
  }

  lidar_handle_ = inno_lidar_open_live(lidar_name_.c_str(), lidar_ip_.c_str(), lidar_port_, protocol_, tmp_udp_port);
  if (lidar_handle_ < 0) {
    inno_log_error("FATAL: Lidar %s invalid handle", lidar_name_.c_str());
    return -1;
  }

  int32_t ret = 0;
  // ros always run externally, so we set timeout longer
  ret = inno_lidar_set_config_name_value(lidar_handle_, "LidarClient_Communication/get_conn_timeout_sec", "5.0");
  if (ret != 0) {
    inno_log_error("%s, inno_lidar_set_config_name_value 'get_conn_timeout_sec 5.0' failed %d", lidar_name_.c_str(),
                   ret);
  }

  // enable client sdk midorder_fix
  ret = inno_lidar_set_config_name_value(lidar_handle_, "LidarClient_StageClientRead/misorder_correct_enable", "1");
  if (ret != 0) {
    inno_log_warning("%s, inno_lidar_set_config_name_value 'misorder_correct_enable 1' failed %d", lidar_name_.c_str(),
                     ret);
  }

  // check lidar status
  char buf[20] = {'\0'};
  ret = inno_lidar_get_attribute_string(lidar_handle_, "enabled", buf, sizeof(buf));

  if (ret != 0) {
    inno_log_error("%s, cannot get lidar status, please check the network connection", lidar_name_.c_str());
  } else {
    double enabled = atof(buf);
    if (enabled == 0) {
      inno_log_error("%s, lidar internal server is off, please turn on the server", lidar_name_.c_str());
    }
  }

  enum InnoReflectanceMode m = reflectance_mode_ ? INNO_REFLECTANCE_MODE_REFLECTIVITY : INNO_REFLECTANCE_MODE_INTENSITY;
  ret = inno_lidar_set_reflectance_mode(lidar_handle_, m);
  if (ret != 0) {
    inno_log_warning("%s, set_reflectance failed", lidar_name_.c_str());
  }

  ret = inno_lidar_set_return_mode(lidar_handle_, (InnoMultipleReturnMode)multiple_return_);
  if (ret != 0) {
    inno_log_warning("%s, set_return_mode failed", lidar_name_.c_str());
  }

  if (param_.enable_falcon_ring) {
    ret = ret = inno_lidar_set_attribute_string(lidar_handle_, "use_ring_id", "1");
    if (ret != 0) {
      inno_log_warning("%s, set use_ring_id failed", lidar_name_.c_str());
    }
    void *converter = inno_lidar_get_ring_id_converter(lidar_handle_);
    ring_id_converter_ = reinterpret_cast<RingIdConverterInterface *>(converter);
    if (ring_id_converter_ == nullptr) {
      inno_log_warning("%s, get ring id converter failed.", lidar_name_.c_str());
    }
  }

  return 0;
}

int32_t DriverLidar::inno_pc_playback_process() {
  lidar_handle_ =
      inno_lidar_open_file(lidar_name_.c_str(), inno_pc_file_.c_str(), false, packet_rate_, file_rewind_, 0);
  if (lidar_handle_ < 0) {
    inno_log_error("FATAL: Lidar %s invalid handle", lidar_name_.c_str());
    return -1;
  }
  return 0;
}

int32_t DriverLidar::pcap_playback_process() {
  InputParam param;
  // the SDK fields are fixed-size char arrays; refuse inputs that would overflow them
  if (pcap_file_.length() >= sizeof(param.pcap_param.filename) ||
      lidar_ip_.length() >= sizeof(param.pcap_param.lidar_ip)) {
    inno_log_error("%s, pcap_file must be shorter than %zu characters and lidar_ip shorter than %zu",
                   lidar_name_.c_str(), sizeof(param.pcap_param.filename), sizeof(param.pcap_param.lidar_ip));
    return -1;
  }
  param.pcap_param.source_type = SOURCE_PCAP;
  strncpy(param.pcap_param.filename, pcap_file_.c_str(), pcap_file_.length() + 1);
  strncpy(param.pcap_param.lidar_ip, lidar_ip_.c_str(), lidar_ip_.length() + 1);
  param.pcap_param.data_port = udp_port_;
  param.pcap_param.message_port = udp_port_;
  param.pcap_param.status_port = udp_port_;
  param.pcap_param.play_rate = packet_rate_;
  param.pcap_param.rewind = file_rewind_;
  inno_log_info("## pcap_file is %s, device_ip_ is %s, play_rate is %d, rewind id %d, %d/%d/%d ##", pcap_file_.c_str(),
                lidar_ip_.c_str(), packet_rate_, file_rewind_, udp_port_, udp_port_, udp_port_);
  lidar_handle_ = inno_lidar_open_ctx(lidar_name_.c_str(), &param);
  if (lidar_handle_ < 0) {
    inno_log_error("FATAL: Lidar %s invalid handle", lidar_name_.c_str());
    return -1;
  }
  return 0;
}

int32_t DriverLidar::set_config_name_value() {
  if (name_value_pairs_.size() > 0) {
    char *rest = NULL;
    char *token;
    char *nv = strdup(name_value_pairs_.c_str());
    inno_log_info("Use name_value_pairs %s", name_value_pairs_.c_str());
    if (nv) {
      for (token = strtok_r(nv, ",", &rest); token != NULL; token = strtok_r(NULL, ",", &rest)) {
        char *eq = strchr(token, '=');
        if (eq) {
          *eq = 0;
          if (inno_lidar_set_config_name_value(lidar_handle_, token, eq + 1) != 0) {
            inno_log_warning("bad name_value pairs %s", nv);
            break;
          }
        } else {
          inno_log_warning("bad name_value pairs %s", nv);
          break;
        }
      }
      free(nv);
    }
  }
  return 0;
}

int32_t DriverLidar::lidar_data_callback(const InnoDataPacket *pkt) {
  is_receive_data_ = true;

  if (current_frame_id_ == -1) {
    frame_start_ts_ = pkt->common.ts_start_us;
    current_frame_id_ = pkt->idx;
    inno_log_info("%s, get first frame id %lu", lidar_name_.c_str(), current_frame_id_);
    return 0;
  }

  if (CHECK_CO_SPHERE_POINTCLOUD_DATA(pkt->type) && (!anglehv_table_init_)) {
    anglehv_table_.resize(kInnoAngleHVTableMaxSize);
    int32_t ret = inno_lidar_get_anglehv_table(lidar_handle_, reinterpret_cast<InnoDataPacket*>(anglehv_table_.data()));
    if (ret == 0) {
      anglehv_table_init_ = true;
      inno_log_info("%s, Get Generic Compact Table", lidar_name_.c_str());
    } else {
      inno_log_error("%s, Get Generic Compact Table failed", lidar_name_.c_str());
    }
  }

  bool is_next_frame = false;
  if (current_frame_id_ != pkt->idx) {
    is_next_frame = true;
    current_frame_id_ = pkt->idx;
  }

  if (packet_mode_) {
    uint64_t pkt_len = sizeof(InnoDataPacket) + pkt->item_number * pkt->item_size;
    packet_publish_cb_(reinterpret_cast<const int8_t *>(pkt), pkt_len, frame_start_ts_, is_next_frame);
    if (is_next_frame) {
      frame_start_ts_ = pkt->common.ts_start_us;
    }
  } else {
    if (is_next_frame) {
      transform_pointcloud();
      frame_publish_cb_(*pcl_pc_ptr, frame_start_ts_);
      frame_start_ts_ = pkt->common.ts_start_us;
      pcl_pc_ptr->clear();
    }
    convert_and_parse(pkt);
  }
  return 0;
}

void DriverLidar::transform_pointcloud() {
  if (transform_enable_) {
    pcl::transformPointCloud(*pcl_pc_ptr, *pcl_pc_ptr, T_2_0_);
  }
}

void DriverLidar::convert_and_parse(const int8_t *pkt) {
  convert_and_parse(reinterpret_cast<const InnoDataPacket *>(pkt));
}

void DriverLidar::convert_and_parse(const InnoDataPacket *pkt) {
  if (CHECK_SPHERE_POINTCLOUD_DATA(pkt->type)) {
    // convert sphere to xyz
    if (anglehv_table_init_) {
      inno_lidar_convert_to_xyz_pointcloud2(
          pkt, reinterpret_cast<InnoDataPacket *>(&data_buffer[0]), data_buffer.size(), false,
          reinterpret_cast<InnoDataPacket *>(anglehv_table_.data()));
    } else {
      InnoDataPacketUtils::convert_to_xyz_pointcloud(*pkt, reinterpret_cast<InnoDataPacket *>(&data_buffer[0]),
                                                     data_buffer.size(), false, ring_id_converter_, nullptr, false);
    }
    data_packet_parse(reinterpret_cast<InnoDataPacket *>(&data_buffer[0]));
  } else if (CHECK_XYZ_POINTCLOUD_DATA(pkt->type)) {
    data_packet_parse(pkt);
  } else {
    inno_log_error("%s, pkt type %d is not supported", lidar_name_.c_str(), pkt->type);
  }
}

void DriverLidar::data_packet_parse(const InnoDataPacket *pkt) {
  // calculate the point timestamp
  current_ts_start_ = pkt->common.ts_start_us / us_in_second_c;
  // adapt different data structures form different lidar
  if (CHECK_EN_XYZ_POINTCLOUD_DATA(pkt->type)) {
    const InnoEnXyzPoint *pt =
      reinterpret_cast<const InnoEnXyzPoint *>(reinterpret_cast<const char *>(pkt) + sizeof(InnoDataPacket));
    point_xyz_data_parse<const InnoEnXyzPoint *>(pkt->use_reflectance, pkt->item_number, pt);
  } else {
    const InnoXyzPoint *pt =
      reinterpret_cast<const InnoXyzPoint *>(reinterpret_cast<const char *>(pkt) + sizeof(InnoDataPacket));
    point_xyz_data_parse<const InnoXyzPoint *>(pkt->use_reflectance, pkt->item_number, pt);
  }
}

template <typename PointType>
void DriverLidar::point_xyz_data_parse(bool is_use_refl, uint32_t point_num, PointType point_ptr) {
  for (uint32_t i = 0; i < point_num; ++i, ++point_ptr) {
    SeyondPoint point;
    if (point_ptr->radius > max_range_ || point_ptr->radius < min_range_) {
      continue;
    }

    if constexpr (std::is_same<PointType, const InnoEnXyzPoint *>::value) {
      point.intensity =
          is_use_refl ? static_cast<float>(point_ptr->reflectance) : static_cast<float>(point_ptr->intensity);
    } else if constexpr (std::is_same<PointType, const InnoXyzPoint *>::value) {
      point.intensity = static_cast<float>(point_ptr->refl);
    }
    if (point.intensity < min_intensity_) {
      continue;
    }
#ifdef ENABLE_XYZIT
    if constexpr (std::is_same<PointType, const InnoEnXyzPoint *>::value) {
      point.elongation = 0;
      point.scan_id = point_ptr->scan_id;
    } else if constexpr (std::is_same<PointType, const InnoXyzPoint *>::value) {
      point.elongation = point_ptr->elongation;
      if (param_.enable_falcon_ring) {
        point.scan_id = point_ptr->ring_id;
      } else {
        point.scan_id = point_ptr->scan_id;
      }
    }
    int32_t roi = point_ptr->in_roi == 3 ? (1 << 2) : 0;
    point.scan_idx = point_ptr->scan_idx;
    point.flags = point_ptr->channel | roi | (point_ptr->facet << 3);
    point.is_2nd_return = point_ptr->is_2nd_return;
    point.timestamp = point_ptr->ts_10us / ten_us_in_second_c + current_ts_start_;
#endif
    float x = point_ptr->x, y = point_ptr->y, z = point_ptr->z;
    if (range_offset_ != 0.0 || range_offset_near_ != 0.0) {
      // Back along the ray, in the lidar's own frame: before coordinate_mode and the extrinsic.
      const double range = point_ptr->radius;
      if (range <= 0.0) {
        continue;
      }
      const double corrected = corrected_range(range, range_offset_, range_offset_near_);
      if (corrected <= 0.0) {
        continue;
      }
      const float scale = static_cast<float>(corrected / range);
      x *= scale;
      y *= scale;
      z *= scale;
    }
    coordinate_transfer(&point, coordinate_mode_, x, y, z);
    pcl_pc_ptr->points.push_back(point);
    ++pcl_pc_ptr->width;
    pcl_pc_ptr->height = 1;
  }
}

void DriverLidar::lidar_message_callback(uint32_t from_remote, enum InnoMessageLevel level, enum InnoMessageCode code,
                                          const char *msg) {
  const char *remote = "";
  if (from_remote) {
    remote = "REMOTE-";
  }
  if (level == INNO_MESSAGE_LEVEL_WARNING) {
    inno_log_warning("%s%s level=%d, code=%d, message=%s", remote, inno_log_header_g[level], level, code, msg);
  } else if (level < INNO_MESSAGE_LEVEL_WARNING) {
    inno_log_error("%s%s level=%d, code=%d, message=%s", remote, inno_log_header_g[level], level, code, msg);
  }

  if ((level <= INNO_MESSAGE_LEVEL_CRITICAL && code != INNO_MESSAGE_CODE_LIB_VERSION_MISMATCH) ||
             (code == INNO_MESSAGE_CODE_CANNOT_READ)) {
    fatal_error_ = true;
  }
}

int32_t DriverLidar::lidar_status_callback(const InnoStatusPacket *pkt) {
  // sanity check
  if (!inno_lidar_check_status_packet(pkt, 0)) {
    inno_log_error("%s, corrupted pkt->idx = %" PRI_SIZEU, lidar_name_.c_str(), pkt->idx);
    return -1;
  }

  if (param_.enable_imu_msg) {
    InnoStatusPacket tmp_pkt = *pkt;
    if (static_cast<InnoLidarType>(pkt->common.lidar_type) == INNO_LIDAR_TYPE_FALCON) {
      inno_lidar_correct_imu_status(pkt, &tmp_pkt);
    }
    std::vector<float> imu_data;
    imu_data.resize(6);

    // only for unit imu data
    // unit g, convert to m/s^2
    const float G = 9.80665f;
    imu_data[0] = static_cast<float>(tmp_pkt.sensor_readings.accel_unit_x) / 100000.0f * G;
    imu_data[1] = static_cast<float>(tmp_pkt.sensor_readings.accel_unit_y) / 100000.0f * G;
    imu_data[2] = static_cast<float>(tmp_pkt.sensor_readings.accel_unit_z) / 100000.0f * G;

    // unit: deg/s, convert to rad/s
    const float DEG2RAD = M_PI / 180.0f;
    imu_data[3] = static_cast<float>(tmp_pkt.sensor_readings.gyro_unit_x) / 100000.0f * DEG2RAD;
    imu_data[4] = static_cast<float>(tmp_pkt.sensor_readings.gyro_unit_y) / 100000.0f * DEG2RAD;
    imu_data[5] = static_cast<float>(tmp_pkt.sensor_readings.gyro_unit_z) / 100000.0f * DEG2RAD;

    // ensure imu data in lidar coordinate before transform
    coordinate_imu(imu_data, coordinate_mode_);

    uint64_t imu_timestamp = (tmp_pkt.sensor_readings.imu_ts_nsec == 0)
                                 ? static_cast<uint64_t> (pkt->common.ts_start_us  * 1000)
                                 : tmp_pkt.sensor_readings.imu_ts_nsec;
    imu_data_publish_cb_(imu_data, imu_timestamp);
  }

  static uint64_t cnt = 0;
  if (cnt++ % 100 == 1) {
    constexpr uint64_t buf_size = 2048;
    char buf[buf_size]{0};

    int32_t ret = inno_lidar_printf_status_packet(pkt, buf, buf_size);
    if (ret > 0) {
      inno_log_info("%s, Received status packet #%" PRI_SIZELU ": %s", lidar_name_.c_str(), cnt, buf);
    } else {
      inno_log_warning("%s, Received status packet #%" PRI_SIZELU ": errorno: %d", lidar_name_.c_str(), cnt, ret);
    }
  }
  return 0;
}

void DriverLidar::input_parameter_check() {
  if (min_range_ >= max_range_) {
    inno_log_error("%s, The maximum range is less than The minimum range", lidar_name_.c_str());
  }

  if (max_range_ < 2.0) {
    inno_log_error("%s, The maximum range is less than the blind spot", lidar_name_.c_str());
  }

  if (min_range_ > 550.0) {
    inno_log_error("%s, The minimum range is greater than the lidar effective distance", lidar_name_.c_str());
  }

  if ((range_offset_ != 0.0 || range_offset_near_ != 0.0) &&
      (min_range_ <= 0.0 || corrected_range(min_range_, range_offset_, range_offset_near_) <= 0.0)) {
    inno_log_error("%s, range_offset %.3f m + range_offset_near %.3f m*m / range leaves no range at min_range %.2f m: "
                   "points that close are dropped", lidar_name_.c_str(), range_offset_, range_offset_near_, min_range_);
  }

  if (!(packet_mode_) && replay_rosbag_flag_) {
    inno_log_warning("%s, The replay_rosbag is only valid in packets mode, turn on packets mode", lidar_name_.c_str());
    packet_mode_ = true;
  }
}

void DriverLidar::connect_lidar() {
  bool started = false;
  do {
    fatal_error_ = false;
    started = (lidar_handle_ > 0 || setup_lidar()) && inno_lidar_start(lidar_handle_) == 0;
    if (!started) {
      inno_log_error("%s, inno_lidar_start failed!", lidar_name_.c_str());
      if (continue_live_) {
        close_lidar();  // reopened by the next try: setup_lidar()'s settings do not reach an offline lidar
      }
      std::unique_lock<std::mutex> lock(running_mutex_);
      running_cv_.wait_for(lock, std::chrono::seconds(10), [this] { return !is_running_; });
    }
  } while (!started && continue_live_ && is_running_);
}

void DriverLidar::start_check_datacallback_thread() {
  check_datacallback_thread_ = std::thread([&]() {
    connect_lidar();

    // check if the lidar is alive
    while (is_running_) {
      if (is_receive_data_.load()) {
        is_receive_data_ = false;
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
      }
      if (is_receive_data_.load()) {
        is_receive_data_ = false;
        inno_log_info("%s is alive", lidar_name_.c_str());
      }
      // fatal error, reconnect
      if (fatal_error_ && continue_live_) {
        // not stop_lidar(): it joins this thread
        close_lidar();
        connect_lidar();
        continue;
      }
      {
        std::unique_lock<std::mutex> lock(running_mutex_);
        running_cv_.wait_for(lock, std::chrono::seconds(10), [this] { return !is_running_; });
      }
    }
    inno_log_info("%s is stopped", lidar_name_.c_str());
  });
}

}  // namespace seyond
