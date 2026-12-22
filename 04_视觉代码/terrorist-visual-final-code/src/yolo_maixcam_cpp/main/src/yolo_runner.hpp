#pragma once

#include <memory>
#include <string>
#include <vector>

#include "maix_image.hpp"
#include "maix_nn_yolo11.hpp"

namespace hf::vision {

struct Detection {
  bool valid = false;
  int class_id = -1;
  std::string label;
  float score = 0.0f;
  int x = 0;
  int y = 0;
  int w = 0;
  int h = 0;
};

// 只负责一个 YOLO11 模型的加载和推理，不碰相机、不打印、不发串口。
class YoloRunner {
 public:
  YoloRunner() = default;
  ~YoloRunner() = default;

  YoloRunner(const YoloRunner&) = delete;
  YoloRunner& operator=(const YoloRunner&) = delete;

  bool load(const std::string& model_path, float conf_th, float iou_th,
            std::string& error);
  bool loaded() const { return detector_ != nullptr; }

  // 取置信度最高的一个目标；没有目标或推理失败时返回 false。
  bool detect(maix::image::Image& image, Detection& out, std::string& error);

  const std::vector<std::string>& labels() const;

 private:
  std::unique_ptr<maix::nn::YOLO11> detector_;
  float conf_th_ = 0.45f;
  float iou_th_ = 0.45f;
};

}  // namespace hf::vision
