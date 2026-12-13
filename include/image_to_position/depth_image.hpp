#pragma once

#include <cstdint>
#include <cstring>
#include <limits>
#include <string>

#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace image_to_position
{

// Bytes per pixel of a supported depth encoding (16UC1 / 32SC1 in mm, 32FC1 in m); 0 if unsupported
inline size_t depthBytesPerPixel(const std::string & encoding)
{
  namespace enc = sensor_msgs::image_encodings;
  if (encoding == enc::TYPE_16UC1) {return sizeof(uint16_t);}
  if (encoding == enc::TYPE_32SC1) {return sizeof(int32_t);}
  if (encoding == enc::TYPE_32FC1) {return sizeof(float);}
  return 0;
}

// Depth in metres at pixel (u, v); NaN if (u, v) is outside the image, the encoding is
// unsupported or step/data do not cover width x height, so a malformed message is never over-read.
inline float depthAt(const sensor_msgs::msg::Image & img, int u, int v)
{
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const size_t bpp = depthBytesPerPixel(img.encoding);
  if (bpp == 0 || u < 0 || v < 0 || u >= static_cast<int>(img.width) ||
    v >= static_cast<int>(img.height)) {return nan;}
  if (img.step < static_cast<size_t>(img.width) * bpp ||
    img.data.size() < static_cast<size_t>(img.height) * img.step) {return nan;}

  const uint8_t * px = img.data.data() + static_cast<size_t>(v) * img.step +
    static_cast<size_t>(u) * bpp;
  if (bpp == sizeof(uint16_t)) {
    uint16_t raw;
    std::memcpy(&raw, px, sizeof(raw));
    return raw / 1000.0f;
  }
  if (img.encoding == sensor_msgs::image_encodings::TYPE_32SC1) {
    int32_t raw;
    std::memcpy(&raw, px, sizeof(raw));
    return raw / 1000.0f;
  }
  float z;
  std::memcpy(&z, px, sizeof(z));
  return z;
}

// Index of pixel (u, v) in a row-major width x height grid; -1 outside it, so u never wraps a row
inline int pixelIndex(int u, int v, uint32_t width, uint32_t height)
{
  if (u < 0 || v < 0 || u >= static_cast<int>(width) || v >= static_cast<int>(height)) {return -1;}
  return v * static_cast<int>(width) + u;
}

// Why detection pixel (u, v) would not be pixel (u, v) of the depth source; empty if it is.
// Detections carry the detector image's frame (sam3_ros and yolo_ros copy the image header).
inline std::string pixelGridMismatch(
  const std::string & det_frame, const std::string & src_frame, uint32_t src_width,
  uint32_t src_height, const sensor_msgs::msg::CameraInfo & info)
{
  auto strip = [](const std::string & f) {return (!f.empty() && f[0] == '/') ? f.substr(1) : f;};
  if (src_width != info.width || src_height != info.height) {
    return "depth source is " + std::to_string(src_width) + "x" + std::to_string(src_height) +
           " but camera info is " + std::to_string(info.width) + "x" + std::to_string(info.height);
  }
  if (!det_frame.empty() && strip(det_frame) != strip(src_frame)) {
    return "detections are in '" + det_frame + "' but the depth source is in '" + src_frame +
           "'; unless both frames coincide, use depth aligned to the detector image "
           "(RealSense: aligned_depth_to_color/image_raw + color/camera_info, depth_image mode)";
  }
  return "";
}

}  // namespace image_to_position
