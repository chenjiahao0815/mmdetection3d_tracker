#include "mmdetection3d_tracker/centerpoint.hpp"
#include <onnxruntime_cxx_api.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace mmdetection3d_tracker
{
namespace
{
// MMDetection3D nuScenes CenterPoint pillar02 / circle-NMS input geometry.
constexpr int grid_size = 512, max_points = 20, max_pillars = 40000, features = 5;
constexpr float origin = -51.2f, cell = .2f;
constexpr int side = 128, plane = side * side;

struct Pillars
{
  std::vector<float> values;
  std::vector<int32_t> counts, coordinates;

  explicit Pillars(const std::vector<LidarPoint> & points)
  {
    std::vector<int> lookup(grid_size * grid_size, -1);
    for (const auto & p : points) {
      if (!(p[0] >= origin && p[0] < -origin && p[1] >= origin && p[1] < -origin &&
            p[2] >= -5.f && p[2] < 3.f)) {
        continue;
      }
      int x = static_cast<int>((p[0] - origin) / cell);
      int y = static_cast<int>((p[1] - origin) / cell);
      if (x >= grid_size || y >= grid_size) {
        continue;
      }
      int & idx = lookup[y * grid_size + x];
      if (idx < 0) {
        if (counts.size() == max_pillars) {
          continue;
        }
        idx = static_cast<int>(counts.size());
        counts.push_back(0);
        coordinates.insert(coordinates.end(), {0, 0, y, x});
        values.resize(counts.size() * max_points * features);
      }
      if (counts[idx] < max_points) {
        auto offset = (idx * max_points + counts[idx]++) * features;
        std::copy(p.begin(), p.end(), values.begin() + offset);
      }
    }
  }
};

template<typename T>
Ort::Value tensor(std::vector<T> & data, std::initializer_list<int64_t> shape)
{
  const auto mem = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
  return Ort::Value::CreateTensor<T>(mem, data.data(), data.size(), shape.begin(), shape.size());
}

std::vector<Box> decode(const std::vector<Ort::Value> & outputs, double threshold)
{
  const std::array<int, 3> channels{10, 48, 12};
  for (size_t i = 0; i < channels.size(); ++i) {
    const auto info = outputs[i].GetTensorTypeAndShapeInfo();
    if (info.GetShape() != std::vector<int64_t>{1, channels[i], side, side} ||
        info.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT) {
      throw std::runtime_error("Expected MMDeploy pillar02 nuScenes CenterPoint head tensors");
    }
  }
  // Task zero is the one-class car head. Other tasks include cyclists and pedestrians.
  const float * logits = outputs[0].GetTensorData<float>();
  const float * reg = outputs[1].GetTensorData<float>();
  const float * rot = outputs[2].GetTensorData<float>();
  std::vector<Box> candidates;
  for (int i = 0; i < plane; ++i) {
    double score = 1. / (1. + std::exp(-static_cast<double>(logits[i])));
    if (!(score >= threshold)) {
      continue;
    }
    Box b;
    b.score = score;
    b.center = {(i % side + reg[i]) * (4 * cell) + origin,
                (i / side + reg[plane + i]) * (4 * cell) + origin, reg[2 * plane + i]};
    b.size = {std::exp(reg[3 * plane + i]), std::exp(reg[4 * plane + i]),
              std::exp(reg[5 * plane + i])};
    const double yaw = std::atan2(rot[i], rot[plane + i]);
    if (!b.center.allFinite() || !b.size.allFinite() || b.size.minCoeff() <= 0 ||
        !std::isfinite(yaw) || b.center.head<2>().cwiseAbs().maxCoeff() > 61.2 ||
        std::abs(b.center.z()) > 10.) {
      continue;
    }
    b.orientation = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ());
    candidates.push_back(b);
  }
  std::sort(candidates.begin(), candidates.end(), [](const Box & a, const Box & b) {
    return a.score > b.score;
  });
  if (candidates.size() > 500) {
    candidates.resize(500);
  }
  std::vector<Box> kept;
  for (const Box & b : candidates) {
    const bool suppressed = std::any_of(kept.begin(), kept.end(), [&](const Box & k) {
      return (k.center - b.center).head<2>().squaredNorm() <= 4.;
    });
    if (!suppressed) {
      kept.push_back(b);
      if (kept.size() == 83) {
        break;
      }
    }
  }
  return kept;
}
}  // namespace

struct CenterPoint::Impl
{
  Ort::Env env{ORT_LOGGING_LEVEL_WARNING, "centerpoint"};
  Ort::Session session{nullptr};
  double threshold;

  Impl(const std::string & model, bool cuda, double score) : threshold(score)
  {
    Ort::SessionOptions options;
    options.SetIntraOpNumThreads(2);
    if (cuda) {
      OrtCUDAProviderOptions provider{};
      provider.cudnn_conv_algo_search = OrtCudnnConvAlgoSearchHeuristic;
      options.AppendExecutionProvider_CUDA(provider);
    }
    session = Ort::Session(env, model.c_str(), options);
  }
};
CenterPoint::CenterPoint(const std::string & model, bool cuda, double threshold)
: impl_(std::make_unique<Impl>(model, cuda, threshold)) {}
CenterPoint::~CenterPoint() = default;

std::vector<Box> CenterPoint::detect(const std::vector<LidarPoint> & points)
{
  Pillars p(points);
  const auto n = static_cast<int64_t>(p.counts.size());
  if (!n) {
    return {};
  }
  std::array<Ort::Value, 3> inputs{
    tensor(p.values, {n, max_points, features}), tensor(p.counts, {n}),
    tensor(p.coordinates, {n, 4})};
  const char * names[] = {"voxels", "num_points", "coors"};
  const char * heads[] = {"cls_score0", "bbox_pred0", "dir_cls_pred0"};
  return decode(impl_->session.Run(Ort::RunOptions{nullptr}, names, inputs.data(), inputs.size(),
                                   heads, 3), impl_->threshold);
}
}
