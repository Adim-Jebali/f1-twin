// Segmentation sémantique de la caméra en C++ : U-Net MobileNetV3 (ONNX) inféré par ONNX Runtime.
// Entrée : sensors/camera/image_raw (rgb8, réduite à 320x180) ; sorties : perception/segmentation (mono8, indices de
// classe), perception/segmentation_color (rgb8, palette Unity, pour RViz) et perception/segmentation_ms (latence).
#include <onnxruntime_cxx_api.h>

#include <array>
#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/float64.hpp"

namespace f1_perception
{

constexpr int kW = 320, kH = 180, kC = 13;
constexpr std::array<std::array<uint8_t, 3>, kC> kPalette{{
  {0, 0, 0}, {128, 64, 128}, {255, 255, 255}, {255, 0, 0}, {0, 255, 128}, {152, 251, 152}, {190, 153, 153},
  {70, 70, 70}, {107, 142, 35}, {244, 35, 232}, {0, 0, 230}, {220, 220, 0}, {0, 0, 142}}};

class SegmentationNode : public rclcpp::Node
{
public:
  explicit SegmentationNode(const rclcpp::NodeOptions & opts = rclcpp::NodeOptions())
  : Node("segmentation", opts), env_(ORT_LOGGING_LEVEL_WARNING, "f1_seg"),
    mem_(Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault))
  {
    const auto model = declare_parameter("model", std::string("unet_mnv3.onnx"));
    Ort::SessionOptions so;
    so.SetIntraOpNumThreads(declare_parameter("threads", 4));
    so.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
    session_ = std::make_unique<Ort::Session>(env_, model.c_str(), so);
    input_.resize(3 * kH * kW);
    logits_.resize(kC * kH * kW);
    pub_ = create_publisher<sensor_msgs::msg::Image>("perception/segmentation", 5);
    pub_color_ = create_publisher<sensor_msgs::msg::Image>("perception/segmentation_color", 5);
    pub_ms_ = create_publisher<std_msgs::msg::Float64>("perception/segmentation_ms", 5);
    sub_ = create_subscription<sensor_msgs::msg::Image>("sensors/camera/image_raw", rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::Image::SharedPtr m) {on_image(*m);});
    RCLCPP_INFO(get_logger(), "U-Net chargé : %s", model.c_str());
  }

private:
  void on_image(const sensor_msgs::msg::Image & m)
  {
    if (m.encoding != "rgb8") {return;}
    const auto t0 = std::chrono::steady_clock::now();
    // réduction au plus proche voisin vers 320x180, NCHW float [0, 255] (normalisation dans le réseau)
    for (int y = 0; y < kH; ++y) {
      const int sy = y * static_cast<int>(m.height) / kH;
      for (int x = 0; x < kW; ++x) {
        const int sx = x * static_cast<int>(m.width) / kW;
        const uint8_t * p = &m.data[sy * m.step + 3 * sx];
        for (int c = 0; c < 3; ++c) {input_[c * kH * kW + y * kW + x] = p[c];}
      }
    }
    const std::array<int64_t, 4> ishape{1, 3, kH, kW}, oshape{1, kC, kH, kW};
    auto in = Ort::Value::CreateTensor<float>(mem_, input_.data(), input_.size(), ishape.data(), 4);
    auto out = Ort::Value::CreateTensor<float>(mem_, logits_.data(), logits_.size(), oshape.data(), 4);
    const char * in_names[] = {"image"};
    const char * out_names[] = {"logits"};
    session_->Run(Ort::RunOptions{nullptr}, in_names, &in, 1, out_names, &out, 1);

    sensor_msgs::msg::Image ids, col;
    ids.header = col.header = m.header;
    ids.height = col.height = kH;
    ids.width = col.width = kW;
    ids.encoding = "mono8"; ids.step = kW; ids.data.resize(kW * kH);
    col.encoding = "rgb8"; col.step = 3 * kW; col.data.resize(3 * kW * kH);
    for (int i = 0; i < kH * kW; ++i) {
      int best = 0;
      for (int c = 1; c < kC; ++c) {
        if (logits_[c * kH * kW + i] > logits_[best * kH * kW + i]) {best = c;}
      }
      ids.data[i] = static_cast<uint8_t>(best);
      for (int k = 0; k < 3; ++k) {col.data[3 * i + k] = kPalette[best][k];}
    }
    pub_->publish(ids);
    pub_color_->publish(col);
    std_msgs::msg::Float64 ms;
    ms.data = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    pub_ms_->publish(ms);
  }

  Ort::Env env_;
  Ort::MemoryInfo mem_;
  std::unique_ptr<Ort::Session> session_;
  std::vector<float> input_, logits_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_, pub_color_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_ms_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
};

}  // namespace f1_perception

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(f1_perception::SegmentationNode)
