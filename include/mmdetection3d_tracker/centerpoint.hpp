#pragma once
#include "mmdetection3d_tracker/tracker.hpp"
#include <array>
#include <memory>
#include <string>

namespace mmdetection3d_tracker
{
using LidarPoint = std::array<float, 5>;  // x, y, z, intensity, time lag
class CenterPoint
{
public:
  CenterPoint(const std::string & model, bool cuda, double threshold);
  ~CenterPoint();
  std::vector<Box> detect(const std::vector<LidarPoint> & points);
private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}
