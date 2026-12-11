#include "hand_eye_calibration/hand_eye.hpp"

#include <cmath>
#include <stdexcept>
#include <string>

#include <opencv2/calib3d.hpp>

namespace hand_eye_calibration
{
namespace
{

bool is_rigid_pose(const Pose & pose)
{
  for (double entry : pose.rotation.val) {
    if (!std::isfinite(entry)) return false;
  }
  for (double entry : pose.translation.val) {
    if (!std::isfinite(entry)) return false;
  }

  constexpr double tolerance = 1e-6;
  const cv::Matx33d identity = cv::Matx33d::eye();
  const cv::Matx33d error = pose.rotation.t() * pose.rotation - identity;
  return cv::norm(error, cv::NORM_INF) <= tolerance &&
         std::abs(cv::determinant(pose.rotation) - 1.0) <= tolerance;
}

}  // namespace

Pose calibrate_eye_in_hand(const std::vector<Sample> & samples)
{
  if (samples.size() < 3) {
    throw std::invalid_argument("手眼标定至少需要三组配对位姿");
  }

  const auto & reference_rotation = samples.front().tool_to_base.rotation;
  const cv::Matx33d identity = cv::Matx33d::eye();
  cv::Matx33d normal_matrix = cv::Matx33d::zeros();
  std::vector<cv::Mat> tool_rotations, tool_translations;
  std::vector<cv::Mat> target_rotations, target_translations;
  tool_rotations.reserve(samples.size());
  tool_translations.reserve(samples.size());
  target_rotations.reserve(samples.size());
  target_translations.reserve(samples.size());

  for (std::size_t index = 0; index < samples.size(); ++index) {
    const auto & [tool, target] = samples[index];
    if (!is_rigid_pose(tool) || !is_rigid_pose(target)) {
      throw std::invalid_argument("样本 " + std::to_string(index + 1) + " 含无效刚体位姿");
    }

    // 仅绕同一根轴转动时，沿该轴的平移无法从相对运动中求出。
    const cv::Matx33d rotation_delta = reference_rotation.t() * tool.rotation - identity;
    normal_matrix += rotation_delta.t() * rotation_delta;
    tool_rotations.emplace_back(tool.rotation);
    tool_translations.emplace_back(tool.translation);
    target_rotations.emplace_back(target.rotation);
    target_translations.emplace_back(target.translation);
  }

  cv::Vec3d singular_values;
  cv::SVD::compute(normal_matrix, singular_values);
  constexpr double rank_tolerance = 1e-12;
  if (singular_values[2] <= rank_tolerance * singular_values[0]) {
    throw std::invalid_argument("工具位姿的相对旋转需要覆盖至少两根非平行轴");
  }

  Pose camera_to_tool;
  try {
    cv::calibrateHandEye(
      tool_rotations, tool_translations, target_rotations, target_translations,
      camera_to_tool.rotation, camera_to_tool.translation, cv::CALIB_HAND_EYE_PARK);
  } catch (const cv::Exception & error) {
    throw std::runtime_error(std::string("OpenCV 手眼标定失败：") + error.what());
  }

  if (!is_rigid_pose(camera_to_tool)) {
    throw std::runtime_error("手眼标定未得到有效刚体变换，请检查位姿配对和旋转范围");
  }
  return camera_to_tool;
}

}  // namespace hand_eye_calibration
