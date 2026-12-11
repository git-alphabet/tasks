#pragma once

#include <vector>

#include <opencv2/core.hpp>

namespace hand_eye_calibration
{

struct Pose
{
  cv::Matx33d rotation;
  cv::Vec3d translation;
};

struct Sample
{
  Pose tool_to_base;
  Pose target_to_camera;
};

// 求相机到工具坐标系的固定变换。输入至少三组配对位姿，平移使用同一单位。
// 输入不合法时抛出 std::invalid_argument，求解失败时抛出 std::runtime_error。
Pose calibrate_eye_in_hand(const std::vector<Sample> & samples);

}  // namespace hand_eye_calibration
