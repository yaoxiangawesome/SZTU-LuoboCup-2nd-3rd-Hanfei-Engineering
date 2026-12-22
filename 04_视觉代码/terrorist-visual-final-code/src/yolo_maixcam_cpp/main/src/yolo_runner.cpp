#include "yolo_runner.hpp"

#include <exception>

namespace hf::vision {
namespace {

const std::vector<std::string> kEmptyLabels;

}  // namespace

bool YoloRunner::load(const std::string& model_path, float conf_th,
                      float iou_th, std::string& error) {
  detector_.reset();
  conf_th_ = conf_th;
  iou_th_ = iou_th;

  try {
    // 和官方 nn_yolo11_detect 示例一致：先构造，再用 load() 检查错误码。
    detector_.reset(new maix::nn::YOLO11("", true));
    const maix::err::Err result = detector_->load(model_path);
    if (result != maix::err::ERR_NONE) {
      error = "加载模型失败 " + model_path + "：err=" +
              std::to_string(static_cast<int>(result));
      detector_.reset();
      return false;
    }
  } catch (std::exception& e) {
    error = "加载模型失败 " + model_path + "：" + e.what();
    detector_.reset();
    return false;
  } catch (...) {
    error = "加载模型失败 " + model_path + "：未知异常";
    detector_.reset();
    return false;
  }

  if (detector_->labels.empty()) {
    error = "模型没有类别名：" + model_path;
    detector_.reset();
    return false;
  }
  return true;
}

bool YoloRunner::detect(maix::image::Image& image, Detection& out,
                        std::string& error) {
  out = Detection{};
  if (!detector_) {
    error = "模型未加载";
    return false;
  }

  maix::nn::Objects* objects = nullptr;
  try {
    objects = detector_->detect(image, conf_th_, iou_th_);
  } catch (std::exception& e) {
    error = std::string("推理失败：") + e.what();
    return false;
  } catch (...) {
    error = "推理失败：未知异常";
    return false;
  }
  if (objects == nullptr) {
    error = "推理没有返回结果";
    return false;
  }

  maix::nn::Object* best = nullptr;
  for (maix::nn::Object* object : *objects) {
    if (object == nullptr) continue;
    if (best == nullptr || object->score > best->score) best = object;
  }

  if (best != nullptr) {
    out.valid = true;
    out.class_id = best->class_id;
    out.score = best->score;
    out.x = best->x;
    out.y = best->y;
    out.w = best->w;
    out.h = best->h;
    if (best->class_id >= 0 &&
        best->class_id < static_cast<int>(detector_->labels.size())) {
      out.label = detector_->labels[best->class_id];
    }
  }

  delete objects;
  return out.valid;
}

const std::vector<std::string>& YoloRunner::labels() const {
  if (!detector_) return kEmptyLabels;
  return detector_->labels;
}

}  // namespace hf::vision
