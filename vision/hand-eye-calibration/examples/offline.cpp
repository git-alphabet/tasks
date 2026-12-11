#include <cmath>
#include <iostream>
#include <vector>

#include "hand_eye_calibration/hand_eye.hpp"

using hand_eye_calibration::Pose;
using hand_eye_calibration::Sample;

namespace
{

cv::Matx33d rotate_x(double angle)
{
  const double c = std::cos(angle);
  const double s = std::sin(angle);
  return {1, 0, 0, 0, c, -s, 0, s, c};
}

cv::Matx33d rotate_y(double angle)
{
  const double c = std::cos(angle);
  const double s = std::sin(angle);
  return {c, 0, s, 0, 1, 0, -s, 0, c};
}

}  // namespace

int main()
{
  const Pose expected{rotate_x(0.2) * rotate_y(-0.1), {0.03, -0.01, 0.08}};
  const Pose target_to_base{rotate_x(-0.3), {0.4, 0.1, 0.7}};
  const std::vector<Pose> tool_poses{
    {rotate_x(0.1), {0.2, 0.1, 0.3}},
    {rotate_y(-0.4), {0.2, 0.2, 0.4}},
    {rotate_x(0.6) * rotate_y(0.3), {0.1, 0.1, 0.4}},
    {rotate_y(0.3) * rotate_x(-0.2), {0.3, 0.2, 0.3}},
  };

  std::vector<Sample> samples;
  for (const auto & tool : tool_poses) {
    const cv::Matx33d camera_to_base_rotation = tool.rotation * expected.rotation;
    const cv::Vec3d camera_to_base_translation =
      tool.rotation * expected.translation + tool.translation;
    // 将固定标定板变换到各次观测的相机坐标系，生成配对样本。
    const Pose target_to_camera{
      camera_to_base_rotation.t() * target_to_base.rotation,
      camera_to_base_rotation.t() * (target_to_base.translation - camera_to_base_translation),
    };
    samples.push_back({tool, target_to_camera});
  }

  const auto estimate = hand_eye_calibration::calibrate_eye_in_hand(samples);
  std::cout << "相机到工具的旋转矩阵\n" << cv::Mat(estimate.rotation)
            << "\n相机到工具的平移（米）\n" << estimate.translation << '\n';

  constexpr double tolerance = 1e-8;
  return cv::norm(estimate.rotation - expected.rotation) < tolerance &&
             cv::norm(estimate.translation - expected.translation) < tolerance
           ? 0
           : 1;
}
