#include "ros2_console_tools/image_viewer.hpp"

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

#include <algorithm>
#include <cctype>

namespace ros2_console_tools {

namespace {

std::string to_lower(std::string text) {
  for (char & character : text) {
    character = static_cast<char>(std::tolower(static_cast<unsigned char>(character)));
  }
  return text;
}

uint8_t luma_from_rgb(uint8_t red, uint8_t green, uint8_t blue) {
  return static_cast<uint8_t>((299u * red + 587u * green + 114u * blue + 500u) / 1000u);
}

uint8_t clamp_u8(int value) {
  return static_cast<uint8_t>(std::clamp(value, 0, 255));
}

void yuv_to_rgb(uint8_t y, uint8_t u, uint8_t v, uint8_t & red, uint8_t & green, uint8_t & blue) {
  const int c = static_cast<int>(y) - 16;
  const int d = static_cast<int>(u) - 128;
  const int e = static_cast<int>(v) - 128;
  red = clamp_u8((298 * c + 409 * e + 128) >> 8);
  green = clamp_u8((298 * c - 100 * d - 208 * e + 128) >> 8);
  blue = clamp_u8((298 * c + 516 * d + 128) >> 8);
}

enum class PixelLayout {
  Mono,
  Rgb,
  Bgr,
  Rgba,
  Bgra,
  Yuy2,
};

// Converts a packed pixel buffer into frame.gray8 (and frame.rgb8 for color layouts).
// The caller has already validated that `data` holds at least step * height bytes.
void fill_frame_pixels(
  const uint8_t * data, uint32_t width, uint32_t height, std::size_t step,
  std::size_t channels, PixelLayout layout, ImageFrame & frame)
{
  frame.gray8.resize(static_cast<std::size_t>(width) * height);
  frame.has_color = layout != PixelLayout::Mono;
  if (frame.has_color) {
    frame.rgb8.resize(static_cast<std::size_t>(width) * height * 3u);
  }
  for (uint32_t row = 0; row < height; ++row) {
    const std::size_t row_offset = static_cast<std::size_t>(row) * step;
    for (uint32_t column = 0; column < width; ++column) {
      const std::size_t src = row_offset + static_cast<std::size_t>(column) * channels;
      const std::size_t dst = static_cast<std::size_t>(row) * width + column;
      const std::size_t color_dst = dst * 3u;
      uint8_t red = 0;
      uint8_t green = 0;
      uint8_t blue = 0;
      switch (layout) {
        case PixelLayout::Mono:
          frame.gray8[dst] = data[src];
          break;
        case PixelLayout::Rgb:
          red = data[src];
          green = data[src + 1];
          blue = data[src + 2];
          frame.gray8[dst] = luma_from_rgb(red, green, blue);
          break;
        case PixelLayout::Bgr:
          red = data[src + 2];
          green = data[src + 1];
          blue = data[src];
          frame.gray8[dst] = luma_from_rgb(red, green, blue);
          break;
        case PixelLayout::Rgba:
          red = data[src];
          green = data[src + 1];
          blue = data[src + 2];
          frame.gray8[dst] = luma_from_rgb(red, green, blue);
          break;
        case PixelLayout::Bgra:
          red = data[src + 2];
          green = data[src + 1];
          blue = data[src];
          frame.gray8[dst] = luma_from_rgb(red, green, blue);
          break;
        case PixelLayout::Yuy2: {
          const std::size_t pair_src =
            row_offset + (static_cast<std::size_t>(column) / 2u) * 4u + ((column % 2u) == 0u ? 0u : 2u);
          frame.gray8[dst] = data[pair_src];
          const std::size_t pair_base = row_offset + (static_cast<std::size_t>(column) / 2u) * 4u;
          yuv_to_rgb(data[pair_src], data[pair_base + 1], data[pair_base + 3], red, green, blue);
          break;
        }
      }
      if (frame.has_color) {
        frame.rgb8[color_dst] = red;
        frame.rgb8[color_dst + 1] = green;
        frame.rgb8[color_dst + 2] = blue;
      }
    }
  }
}

}  // namespace

ImageViewerBackend::ImageViewerBackend(const std::string & topic, ImageSourceType source_type)
: Node("image_viewer"),
  topic_(this->declare_parameter<std::string>("topic", topic.empty() ? "/image" : topic)),
  source_type_(source_type)
{
  const std::string theme_config_path =
    this->declare_parameter<std::string>("theme_config_path", tui::default_theme_config_path());
  std::string theme_error;
  if (!tui::load_theme_from_file(theme_config_path, &theme_error)) {
    if (theme_config_path != tui::default_theme_config_path()) {
      RCLCPP_WARN(this->get_logger(), "%s", theme_error.c_str());
    }
  }

  render_hz_ = std::max(1.0, this->declare_parameter<double>("render_hz", 10.0));

  const std::string transport = to_lower(this->declare_parameter<std::string>(
    "transport", source_type == ImageSourceType::Compressed ? "compressed" : "raw"));
  if (transport == "compressed") {
    source_type_ = ImageSourceType::Compressed;
  } else if (transport == "raw") {
    source_type_ = ImageSourceType::Raw;
  } else {
    RCLCPP_WARN(
      this->get_logger(), "Unknown transport '%s' (expected 'raw' or 'compressed'); using raw.",
      transport.c_str());
    source_type_ = ImageSourceType::Raw;
  }

  if (source_type_ == ImageSourceType::Compressed) {
    compressed_subscription_ = this->create_subscription<CompressedImage>(
      topic_,
      rclcpp::SensorDataQoS(),
      std::bind(&ImageViewerBackend::compressed_image_callback, this, std::placeholders::_1));
  } else {
    subscription_ = this->create_subscription<Image>(
      topic_,
      rclcpp::SensorDataQoS(),
      std::bind(&ImageViewerBackend::image_callback, this, std::placeholders::_1));
  }
}

void ImageViewerBackend::image_callback(Image::ConstSharedPtr message) {
  auto frame = std::make_shared<ImageFrame>();
  std::string error;
  const bool decoded = decode_to_frame(*message, *frame, error);
  store_decode_result(decoded, std::move(frame), std::move(error));
}

void ImageViewerBackend::compressed_image_callback(CompressedImage::ConstSharedPtr message) {
  auto frame = std::make_shared<ImageFrame>();
  std::string error;
  const bool decoded = decode_compressed_to_frame(*message, *frame, error);
  store_decode_result(decoded, std::move(frame), std::move(error));
}

void ImageViewerBackend::store_decode_result(
  bool decoded, std::shared_ptr<ImageFrame> frame, std::string error)
{
  std::lock_guard<std::mutex> lock(latest_frame_mutex_);
  if (!decoded) {
    latest_frame_.reset();
    latest_error_ = std::move(error);
    return;
  }
  latest_frame_ = std::move(frame);
  latest_error_.clear();
}

std::shared_ptr<const ImageFrame> ImageViewerBackend::latest_frame_snapshot() const {
  std::lock_guard<std::mutex> lock(latest_frame_mutex_);
  return latest_frame_;
}

std::string ImageViewerBackend::latest_error_snapshot() const {
  std::lock_guard<std::mutex> lock(latest_frame_mutex_);
  return latest_error_;
}

bool ImageViewerBackend::decode_to_frame(
  const Image & message, ImageFrame & frame, std::string & error) const
{
  frame = ImageFrame();
  frame.topic = topic_;
  frame.source_encoding = message.encoding;
  frame.width = message.width;
  frame.height = message.height;
  frame.stamp = message.header.stamp;
  frame.frame_id = message.header.frame_id;

  if (message.width == 0 || message.height == 0) {
    error = "image has zero width or height";
    return false;
  }

  const std::string encoding = to_lower(message.encoding);
  std::size_t channels = 0;
  PixelLayout layout = PixelLayout::Mono;

  if (encoding == "mono8" || encoding == "8uc1") {
    channels = 1;
    layout = PixelLayout::Mono;
  } else if (encoding == "rgb8") {
    channels = 3;
    layout = PixelLayout::Rgb;
  } else if (encoding == "bgr8") {
    channels = 3;
    layout = PixelLayout::Bgr;
  } else if (encoding == "rgba8") {
    channels = 4;
    layout = PixelLayout::Rgba;
  } else if (encoding == "bgra8") {
    channels = 4;
    layout = PixelLayout::Bgra;
  } else if (
    encoding == "yuv422_yuy2" || encoding == "yuy2" ||
    encoding == "yuyv" || encoding == "yuv422")
  {
    channels = 2;
    layout = PixelLayout::Yuy2;
  } else {
    error = "unsupported encoding '" + message.encoding + "'";
    return false;
  }

  const std::size_t min_step = static_cast<std::size_t>(message.width) * channels;
  if (message.step < min_step) {
    error = "image step is smaller than width * channels";
    return false;
  }

  const std::size_t required_bytes = static_cast<std::size_t>(message.step) * message.height;
  if (message.data.size() < required_bytes) {
    error = "image data buffer is truncated";
    return false;
  }

  fill_frame_pixels(
    message.data.data(), message.width, message.height, message.step, channels, layout, frame);
  return true;
}

bool ImageViewerBackend::decode_compressed_to_frame(
  const CompressedImage & message, ImageFrame & frame, std::string & error) const
{
  frame = ImageFrame();
  frame.topic = topic_;
  frame.source_encoding = message.format;
  frame.stamp = message.header.stamp;
  frame.frame_id = message.header.frame_id;

  if (message.data.empty()) {
    error = "compressed image data is empty";
    return false;
  }

  // compressedDepth payloads start with a ConfigHeader before the PNG; not supported.
  if (to_lower(message.format).find("compresseddepth") != std::string::npos) {
    error = "unsupported compressed format '" + message.format + "'";
    return false;
  }

  // cv::imdecode detects JPEG/PNG from the payload's magic bytes, so the format string
  // ("jpeg", "png", "bgr8; jpeg compressed bgr8", ...) is only used for display.
  // IMREAD_ANYCOLOR keeps grayscale images single-channel and yields BGR otherwise.
  cv::Mat decoded;
  try {
    decoded = cv::imdecode(message.data, cv::IMREAD_ANYCOLOR);
  } catch (const cv::Exception & exception) {
    error = "failed to decode '" + message.format + "' image: " + exception.what();
    return false;
  }
  if (decoded.empty()) {
    error = "failed to decode '" + message.format + "' image";
    return false;
  }
  if (decoded.depth() != CV_8U) {
    error = "decoded image is not 8-bit";
    return false;
  }

  PixelLayout layout = PixelLayout::Mono;
  switch (decoded.channels()) {
    case 1:
      layout = PixelLayout::Mono;
      break;
    case 3:
      layout = PixelLayout::Bgr;
      break;
    case 4:
      layout = PixelLayout::Bgra;
      break;
    default:
      error = "decoded image has unsupported channel count " + std::to_string(decoded.channels());
      return false;
  }

  frame.width = static_cast<uint32_t>(decoded.cols);
  frame.height = static_cast<uint32_t>(decoded.rows);
  fill_frame_pixels(
    decoded.ptr<uint8_t>(0), frame.width, frame.height, decoded.step[0],
    static_cast<std::size_t>(decoded.channels()), layout, frame);
  return true;
}

}  // namespace ros2_console_tools
