#include <gtest/gtest.h>

#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

#include <cstdlib>

#include <rclcpp/rclcpp.hpp>

#define private public
#include "ros2_console_tools/image_viewer.hpp"
#undef private

namespace ros2_console_tools {
namespace {

class ImageViewerBackendTest : public ::testing::Test {
protected:
  static void SetUpTestSuite() {
    int argc = 0;
    char ** argv = nullptr;
    rclcpp::init(argc, argv);
  }

  static void TearDownTestSuite() {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }
};

TEST_F(ImageViewerBackendTest, DecodesMono8Image) {
  ImageViewerBackend backend("/camera/image");
  sensor_msgs::msg::Image image;
  image.width = 3;
  image.height = 2;
  image.step = 3;
  image.encoding = "mono8";
  image.data = {10, 20, 30, 40, 50, 60};

  ImageFrame frame;
  std::string error;
  ASSERT_TRUE(backend.decode_to_frame(image, frame, error)) << error;
  EXPECT_EQ(frame.topic, "/camera/image");
  EXPECT_EQ(frame.width, 3u);
  EXPECT_EQ(frame.height, 2u);
  EXPECT_EQ(frame.gray8, image.data);
  EXPECT_FALSE(frame.has_color);
  EXPECT_TRUE(frame.rgb8.empty());
}

TEST_F(ImageViewerBackendTest, ConvertsBgr8ImageToColorAndGrayscale) {
  ImageViewerBackend backend("/camera/image");
  sensor_msgs::msg::Image image;
  image.width = 2;
  image.height = 1;
  image.step = 6;
  image.encoding = "bgr8";
  image.data = {
    255, 0, 0,
    0, 255, 0,
  };

  ImageFrame frame;
  std::string error;
  ASSERT_TRUE(backend.decode_to_frame(image, frame, error)) << error;
  ASSERT_EQ(frame.gray8.size(), 2u);
  EXPECT_EQ(frame.gray8[0], 29u);
  EXPECT_EQ(frame.gray8[1], 150u);
  EXPECT_TRUE(frame.has_color);
  EXPECT_EQ(frame.rgb8, std::vector<uint8_t>({0, 0, 255, 0, 255, 0}));
}

TEST_F(ImageViewerBackendTest, ExtractsLumaFromYuv422Yuy2Image) {
  ImageViewerBackend backend("/camera/image");
  sensor_msgs::msg::Image image;
  image.width = 4;
  image.height = 1;
  image.step = 8;
  image.encoding = "yuv422_yuy2";
  image.data = {
    12, 128, 34, 140,
    56, 120, 78, 130,
  };

  ImageFrame frame;
  std::string error;
  ASSERT_TRUE(backend.decode_to_frame(image, frame, error)) << error;
  ASSERT_EQ(frame.gray8.size(), 4u);
  EXPECT_EQ(frame.gray8[0], 12u);
  EXPECT_EQ(frame.gray8[1], 34u);
  EXPECT_EQ(frame.gray8[2], 56u);
  EXPECT_EQ(frame.gray8[3], 78u);
  EXPECT_TRUE(frame.has_color);
  EXPECT_EQ(frame.rgb8.size(), 12u);
}

TEST_F(ImageViewerBackendTest, RejectsUnsupportedEncodings) {
  ImageViewerBackend backend("/camera/image");
  sensor_msgs::msg::Image image;
  image.width = 2;
  image.height = 2;
  image.step = 4;
  image.encoding = "mono16";
  image.data = {0, 0, 0, 0, 0, 0, 0, 0};

  ImageFrame frame;
  std::string error;
  EXPECT_FALSE(backend.decode_to_frame(image, frame, error));
  EXPECT_NE(error.find("unsupported encoding"), std::string::npos);
}

sensor_msgs::msg::CompressedImage encode_compressed(
  const cv::Mat & image, const std::string & extension, const std::string & format)
{
  sensor_msgs::msg::CompressedImage message;
  message.format = format;
  std::vector<uint8_t> buffer;
  EXPECT_TRUE(cv::imencode(extension, image, buffer));
  message.data = buffer;
  return message;
}

TEST_F(ImageViewerBackendTest, CompressedSourceCreatesCompressedSubscription) {
  ImageViewerBackend backend("/camera/image/compressed", ImageSourceType::Compressed);
  EXPECT_EQ(backend.source_type_, ImageSourceType::Compressed);
  EXPECT_NE(backend.compressed_subscription_, nullptr);
  EXPECT_EQ(backend.subscription_, nullptr);
}

TEST_F(ImageViewerBackendTest, DecodesLosslessPngExactly) {
  ImageViewerBackend backend("/camera/image/compressed", ImageSourceType::Compressed);
  // 2x1 BGR image: pure red, pure green.
  cv::Mat image(1, 2, CV_8UC3);
  image.at<cv::Vec3b>(0, 0) = cv::Vec3b(0, 0, 255);
  image.at<cv::Vec3b>(0, 1) = cv::Vec3b(0, 255, 0);
  auto message = encode_compressed(image, ".png", "png");
  message.header.frame_id = "camera_optical_frame";

  ImageFrame frame;
  std::string error;
  ASSERT_TRUE(backend.decode_compressed_to_frame(message, frame, error)) << error;
  EXPECT_EQ(frame.topic, "/camera/image/compressed");
  EXPECT_EQ(frame.source_encoding, "png");
  EXPECT_EQ(frame.frame_id, "camera_optical_frame");
  EXPECT_EQ(frame.width, 2u);
  EXPECT_EQ(frame.height, 1u);
  EXPECT_TRUE(frame.has_color);
  EXPECT_EQ(frame.rgb8, std::vector<uint8_t>({255, 0, 0, 0, 255, 0}));
  EXPECT_EQ(frame.gray8, std::vector<uint8_t>({76, 150}));
}

TEST_F(ImageViewerBackendTest, DecodesGrayscalePngAsMono) {
  ImageViewerBackend backend("/camera/image/compressed", ImageSourceType::Compressed);
  cv::Mat image = (cv::Mat_<uint8_t>(2, 3) << 10, 20, 30, 40, 50, 60);
  const auto message = encode_compressed(image, ".png", "mono8; png compressed ");

  ImageFrame frame;
  std::string error;
  ASSERT_TRUE(backend.decode_compressed_to_frame(message, frame, error)) << error;
  EXPECT_EQ(frame.width, 3u);
  EXPECT_EQ(frame.height, 2u);
  EXPECT_FALSE(frame.has_color);
  EXPECT_TRUE(frame.rgb8.empty());
  EXPECT_EQ(frame.gray8, std::vector<uint8_t>({10, 20, 30, 40, 50, 60}));
}

TEST_F(ImageViewerBackendTest, DecodesJpegWithinTolerance) {
  ImageViewerBackend backend("/camera/image/compressed", ImageSourceType::Compressed);
  // Solid colour so JPEG artifacts stay small.
  cv::Mat image(8, 16, CV_8UC3, cv::Scalar(200, 100, 50));  // BGR
  const auto message = encode_compressed(image, ".jpg", "jpeg");

  ImageFrame frame;
  std::string error;
  ASSERT_TRUE(backend.decode_compressed_to_frame(message, frame, error)) << error;
  EXPECT_EQ(frame.source_encoding, "jpeg");
  EXPECT_EQ(frame.width, 16u);
  EXPECT_EQ(frame.height, 8u);
  EXPECT_TRUE(frame.has_color);
  ASSERT_EQ(frame.rgb8.size(), 16u * 8u * 3u);
  ASSERT_EQ(frame.gray8.size(), 16u * 8u);
  constexpr int kTolerance = 6;
  for (std::size_t pixel = 0; pixel < frame.gray8.size(); ++pixel) {
    EXPECT_LE(std::abs(static_cast<int>(frame.rgb8[pixel * 3u]) - 50), kTolerance);
    EXPECT_LE(std::abs(static_cast<int>(frame.rgb8[pixel * 3u + 1u]) - 100), kTolerance);
    EXPECT_LE(std::abs(static_cast<int>(frame.rgb8[pixel * 3u + 2u]) - 200), kTolerance);
  }
}

TEST_F(ImageViewerBackendTest, RejectsCorruptCompressedPayload) {
  ImageViewerBackend backend("/camera/image/compressed", ImageSourceType::Compressed);
  sensor_msgs::msg::CompressedImage message;
  message.format = "jpeg";
  message.data = {0xff, 0xd8, 0x01, 0x02, 0x03, 0x04};

  ImageFrame frame;
  std::string error;
  EXPECT_FALSE(backend.decode_compressed_to_frame(message, frame, error));
  EXPECT_NE(error.find("failed to decode"), std::string::npos) << error;
}

TEST_F(ImageViewerBackendTest, RejectsEmptyCompressedPayload) {
  ImageViewerBackend backend("/camera/image/compressed", ImageSourceType::Compressed);
  sensor_msgs::msg::CompressedImage message;
  message.format = "jpeg";

  ImageFrame frame;
  std::string error;
  EXPECT_FALSE(backend.decode_compressed_to_frame(message, frame, error));
  EXPECT_NE(error.find("empty"), std::string::npos) << error;
}

TEST_F(ImageViewerBackendTest, RejectsCompressedDepthFormat) {
  ImageViewerBackend backend("/camera/depth/compressedDepth", ImageSourceType::Compressed);
  cv::Mat image(2, 2, CV_8UC1, cv::Scalar(0));
  const auto message = encode_compressed(image, ".png", "16UC1; compressedDepth png");

  ImageFrame frame;
  std::string error;
  EXPECT_FALSE(backend.decode_compressed_to_frame(message, frame, error));
  EXPECT_NE(error.find("unsupported compressed format"), std::string::npos) << error;
}

}  // namespace
}  // namespace ros2_console_tools
