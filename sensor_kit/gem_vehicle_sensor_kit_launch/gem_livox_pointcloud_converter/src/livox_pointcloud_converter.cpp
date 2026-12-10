// Copyright 2026 Zillur Rahman
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Converts the livox_ros_driver2 PointCloud2 (xfer_format 0, LivoxPointXyzrtlt)
//   {x, y, z, intensity(f32 reflectivity 0-255), tag(u8), line(u8), timestamp(f64 absolute ns)}
// into the Autoware PointXYZIRCAEDT layout
//   {x, y, z, intensity(u8), return_type(u8), channel(u16), azimuth, elevation, distance, time_stamp}
//
// x/y/z are copied bit-for-bit and the header (frame, stamp) is kept. The only points removed are
// the driver's (0, 0, 0) "no return" placeholders and non-finite points (plus the optional
// min/max distance gate, which is off by default). No points are added, merged or reordered.
// The Livox tag field (noise / confidence flags) has no place in PointXYZIRCAEDT and is dropped.

#include <autoware/point_types/types.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace gem_livox_pointcloud_converter
{
using autoware::point_types::PointXYZIRCAEDT;
using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;

namespace
{
constexpr float kTwoPi = 2.0F * static_cast<float>(M_PI);

std::optional<PointField> find_field(const PointCloud2 & msg, const std::string & name)
{
  for (const auto & f : msg.fields) {
    if (f.name == name && f.count == 1) {
      return f;
    }
  }
  return std::nullopt;
}

// Reads a scalar of any PointField datatype as double.
double read_as_double(const uint8_t * p, uint8_t datatype)
{
  switch (datatype) {
    case PointField::INT8: {
      int8_t v;
      std::memcpy(&v, p, sizeof(v));
      return v;
    }
    case PointField::UINT8:
      return *p;
    case PointField::INT16: {
      int16_t v;
      std::memcpy(&v, p, sizeof(v));
      return v;
    }
    case PointField::UINT16: {
      uint16_t v;
      std::memcpy(&v, p, sizeof(v));
      return v;
    }
    case PointField::INT32: {
      int32_t v;
      std::memcpy(&v, p, sizeof(v));
      return v;
    }
    case PointField::UINT32: {
      uint32_t v;
      std::memcpy(&v, p, sizeof(v));
      return v;
    }
    case PointField::FLOAT32: {
      float v;
      std::memcpy(&v, p, sizeof(v));
      return v;
    }
    case PointField::FLOAT64: {
      double v;
      std::memcpy(&v, p, sizeof(v));
      return v;
    }
    default:
      return 0.0;
  }
}

PointField make_field(const std::string & name, uint32_t offset, uint8_t datatype)
{
  PointField f;
  f.name = name;
  f.offset = offset;
  f.datatype = datatype;
  f.count = 1;
  return f;
}

std::vector<PointField> make_xyzircaedt_fields()
{
  return {
    make_field("x", offsetof(PointXYZIRCAEDT, x), PointField::FLOAT32),
    make_field("y", offsetof(PointXYZIRCAEDT, y), PointField::FLOAT32),
    make_field("z", offsetof(PointXYZIRCAEDT, z), PointField::FLOAT32),
    make_field("intensity", offsetof(PointXYZIRCAEDT, intensity), PointField::UINT8),
    make_field("return_type", offsetof(PointXYZIRCAEDT, return_type), PointField::UINT8),
    make_field("channel", offsetof(PointXYZIRCAEDT, channel), PointField::UINT16),
    make_field("azimuth", offsetof(PointXYZIRCAEDT, azimuth), PointField::FLOAT32),
    make_field("elevation", offsetof(PointXYZIRCAEDT, elevation), PointField::FLOAT32),
    make_field("distance", offsetof(PointXYZIRCAEDT, distance), PointField::FLOAT32),
    make_field("time_stamp", offsetof(PointXYZIRCAEDT, time_stamp), PointField::UINT32),
  };
}
}  // namespace

class LivoxPointCloudConverter : public rclcpp::Node
{
public:
  explicit LivoxPointCloudConverter(const rclcpp::NodeOptions & options)
  : Node("livox_pointcloud_converter", options), output_fields_(make_xyzircaedt_fields())
  {
    // Livox reflectivity is already 0-255; scale 1.0 keeps it unchanged.
    intensity_scale_ = declare_parameter<double>("intensity_scale", 1.0);
    // Distance gate [m]; the defaults keep every real return.
    min_distance_ = declare_parameter<double>("min_distance", 0.0);
    max_distance_ = declare_parameter<double>("max_distance", 1000.0);

    pub_ = create_publisher<PointCloud2>("output", rclcpp::SensorDataQoS().keep_last(1));
    sub_ = create_subscription<PointCloud2>(
      "input", rclcpp::SensorDataQoS().keep_last(1),
      [this](const PointCloud2::ConstSharedPtr msg) { on_pointcloud(msg); });

    RCLCPP_INFO(get_logger(), "Livox -> PointXYZIRCAEDT converter started");
  }

private:
  void on_pointcloud(const PointCloud2::ConstSharedPtr & in)
  {
    if (pub_->get_subscription_count() == 0 && pub_->get_intra_process_subscription_count() == 0) {
      return;
    }

    const auto fx = find_field(*in, "x");
    const auto fy = find_field(*in, "y");
    const auto fz = find_field(*in, "z");
    const auto fi = find_field(*in, "intensity");
    const auto fline = find_field(*in, "line");
    const auto ft = find_field(*in, "timestamp");

    if (
      !fx || !fy || !fz || fx->datatype != PointField::FLOAT32 ||
      fy->datatype != PointField::FLOAT32 || fz->datatype != PointField::FLOAT32) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000, "Input cloud has no float32 x/y/z fields; dropping.");
      return;
    }
    if (!fi || !fline || !ft) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Input cloud is missing 'intensity', 'line' or 'timestamp'. Set the livox_ros_driver2 "
        "xfer_format to 0 (PointXYZRTLT).");
      return;
    }

    // Per-point timestamps are absolute [ns]; Autoware wants the offset from header.stamp.
    const double header_ns = static_cast<double>(rclcpp::Time(in->header.stamp).nanoseconds());
    constexpr double kMaxOffsetNs = static_cast<double>(std::numeric_limits<uint32_t>::max());

    const size_t n_in = static_cast<size_t>(in->width) * in->height;
    auto out = std::make_unique<PointCloud2>();
    out->header = in->header;
    out->height = 1;
    out->fields = output_fields_;
    out->is_bigendian = false;
    out->point_step = sizeof(PointXYZIRCAEDT);
    out->data.resize(n_in * sizeof(PointXYZIRCAEDT));

    const uint8_t * in_data = in->data.data();
    uint8_t * out_ptr = out->data.data();
    size_t n_out = 0;
    size_t n_offset_clamped = 0;

    // Livox scans non-repetitively, so the input order (by time) is kept as is.
    for (uint32_t row = 0; row < in->height; ++row) {
      const uint8_t * row_ptr = in_data + static_cast<size_t>(row) * in->row_step;
      for (uint32_t col = 0; col < in->width; ++col) {
        const uint8_t * p = row_ptr + static_cast<size_t>(col) * in->point_step;

        float x;
        float y;
        float z;
        std::memcpy(&x, p + fx->offset, sizeof(float));
        std::memcpy(&y, p + fy->offset, sizeof(float));
        std::memcpy(&z, p + fz->offset, sizeof(float));
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
          continue;
        }
        if (x == 0.0F && y == 0.0F && z == 0.0F) {
          continue;  // driver placeholder for "no return"
        }

        const float xy = std::hypot(x, y);
        const float distance = std::hypot(xy, z);
        if (distance <= min_distance_ || distance > max_distance_) {
          continue;
        }

        // Velodyne azimuth convention (clockwise), same as gem_ouster_pointcloud_converter.
        float azimuth = std::atan2(-y, x);
        if (azimuth < 0.0F) {
          azimuth += kTwoPi;
        }

        const double raw_intensity = read_as_double(p + fi->offset, fi->datatype) * intensity_scale_;
        double offset_ns = read_as_double(p + ft->offset, ft->datatype) - header_ns;
        if (offset_ns < 0.0 || offset_ns > kMaxOffsetNs) {
          ++n_offset_clamped;
          offset_ns = std::clamp(offset_ns, 0.0, kMaxOffsetNs);
        }

        PointXYZIRCAEDT pt;
        pt.x = x;
        pt.y = y;
        pt.z = z;
        pt.intensity = static_cast<uint8_t>(std::clamp(std::round(raw_intensity), 0.0, 255.0));
        pt.return_type = autoware::point_types::ReturnType::SINGLE_STRONGEST;
        pt.channel = static_cast<uint16_t>(read_as_double(p + fline->offset, fline->datatype));
        pt.azimuth = azimuth;
        pt.elevation = std::atan2(z, xy);
        pt.distance = distance;
        pt.time_stamp = static_cast<uint32_t>(std::llround(offset_ns));

        std::memcpy(out_ptr, &pt, sizeof(PointXYZIRCAEDT));
        out_ptr += sizeof(PointXYZIRCAEDT);
        ++n_out;
      }
    }

    if (n_offset_clamped > 0) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "%zu point timestamps were outside [header.stamp, header.stamp + 4.29 s] and were clamped",
        n_offset_clamped);
    }

    out->data.resize(n_out * sizeof(PointXYZIRCAEDT));
    out->width = static_cast<uint32_t>(n_out);
    out->row_step = out->width * out->point_step;
    out->is_dense = true;
    pub_->publish(std::move(out));
  }

  double intensity_scale_;
  double min_distance_;
  double max_distance_;
  const std::vector<PointField> output_fields_;

  rclcpp::Publisher<PointCloud2>::SharedPtr pub_;
  rclcpp::Subscription<PointCloud2>::SharedPtr sub_;
};

}  // namespace gem_livox_pointcloud_converter

RCLCPP_COMPONENTS_REGISTER_NODE(gem_livox_pointcloud_converter::LivoxPointCloudConverter)
