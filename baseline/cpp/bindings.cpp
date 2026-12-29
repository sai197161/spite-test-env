// spite_core: Python wrapper around open-spite's DynamicRoadmapTool for a disc robot in the plane.
//
// Roadmap edges are straight translations of the disc. open-spite builds, per edge, an outer box
// (OBB of the swept volume) and an inner swept sphere. For each obstacle it gets an outer box and
// inscribed circles. After update():
//   VALID   = outer boxes miss            -> edge is free
//   INVALID = inner shapes touch          -> edge is blocked
//   UNKNOWN = in between                  -> the caller does an exact check
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <array>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <streambuf>
#include <vector>

#include "DynamicRoadmapTool.h"

namespace py = pybind11;
using Drm = DynamicRoadmapTool;
using P3 = Drm::Point3d;

namespace {

constexpr double kZ = 0.1;        // height of the robot's inscribed sphere and the obstacle circles
constexpr double kHalfZ = 0.1;    // half height of the robot's outer box
constexpr double kFar = 1e6;      // parking spot for obstacles that are not present
constexpr int kSides = 24;        // polygon around the disc

// open-spite prints on every query; drop that while calling it
struct Quiet {
  struct Null : std::streambuf { int overflow(int c) override { return c; } } null;
  std::streambuf* old = std::cout.rdbuf(&null);
  ~Quiet() { std::cout.rdbuf(old); }
};

}  // namespace

class SpiteRoadmap {
 public:
  explicit SpiteRoadmap(double radius) : m_radius(radius) {
    m_drm.SetUseMVBB(true);
    m_drm.SetUseUnderApprox(true);
    m_drm.SetBodySpheres({{open_spite::SphereInBody{P3(0, 0, 0), radius}}});
  }

  void AddEdge(size_t a, size_t b, double ax, double ay, double bx, double by) {
    open_spite::BodyMotion m;
    // the disc moves in a straight line, so its two end poses span the whole swept volume;
    // the polygon is drawn around the disc (not inside it) to keep the outer box conservative
    const double r = m_radius / std::cos(M_PI / kSides);
    for (auto [x, y] : {std::array<double, 2>{ax, ay}, std::array<double, 2>{bx, by}}) {
      for (int i = 0; i < kSides; ++i) {
        const double t = 2 * M_PI * i / kSides;
        for (double z : {kZ - kHalfZ, kZ + kHalfZ})
          m.cloud.emplace_back(x + r * std::cos(t), y + r * std::sin(t), z);
      }
      open_spite::Transformation3d tf;
      tf.translation = {x, y, kZ};
      m.transforms.push_back(tf);
    }
    std::vector<open_spite::BodyMotion> motions{m};
    m_drm.AddEdge(a, b, motions);
  }

  void Build(double xmin, double ymin, double xmax, double ymax) {
    Quiet q;
    m_drm.Build({xmin, ymin, -1.0}, {xmax, ymax, 1.0});
  }

  // rect: 4 corners in order (origin, +x, +x+y, +y); circles: (x, y, r) inside the obstacle
  void SetObstacle(size_t id, const std::vector<std::array<double, 2>>& rect,
                   const std::vector<std::array<double, 3>>& circles) {
    if (rect.size() != 4) throw std::invalid_argument("rect needs 4 corners");
    const double lo = kZ - 2 * kHalfZ, hi = kZ + 2 * kHalfZ;
    auto p = [&](int i, double z) { return P3(rect[i][0], rect[i][1], z); };
    OrientedBoundingBox obb;
    obb.SetOBB(p(0, lo), p(1, lo), p(3, lo), p(0, hi), p(2, lo), p(1, hi), p(3, hi), p(2, hi));
    m_drm.UpdateObstacleOBB(id, obb);
    std::vector<Drm::Sphere> spheres;
    for (const auto& c : circles) spheres.push_back({P3(c[0], c[1], kZ), c[2]});
    m_drm.UpdateObstacleSpheres(id, spheres);
  }

  void RemoveObstacle(size_t id) {
    m_drm.UpdateObstacleAABB(id, Drm::Box3d(P3(kFar, kFar, kFar), P3(kFar + 1, kFar + 1, kFar + 1)));
    m_drm.UpdateObstacleSpheres(id, {});
  }

  void Update() {
    Quiet q;
    m_drm.ShallowUpdate();
  }

  Drm::Validity Label(size_t a, size_t b) const { return m_drm.GetEdgeValidity(a, b); }

 private:
  double m_radius;
  Drm m_drm;
};

PYBIND11_MODULE(spite_core, m) {
  m.doc() = "open-spite roadmap labelling for a disc robot";
  py::enum_<Drm::Validity>(m, "Validity")
      .value("VALID", Drm::Validity::VALID)
      .value("UNKNOWN", Drm::Validity::UNKNOWN)
      .value("INVALID", Drm::Validity::INVALID);
  py::class_<SpiteRoadmap>(m, "SpiteRoadmap")
      .def(py::init<double>(), py::arg("radius"))
      .def("add_edge", &SpiteRoadmap::AddEdge)
      .def("build", &SpiteRoadmap::Build)
      .def("set_obstacle", &SpiteRoadmap::SetObstacle)
      .def("remove_obstacle", &SpiteRoadmap::RemoveObstacle)
      .def("update", &SpiteRoadmap::Update)
      .def("label", &SpiteRoadmap::Label);
}
