#include "backends/coal/checker.hpp"

#include <coal/data_types.h>
#include <coal/shape/geometric_shapes.h>

#include <array>
#include <cstddef>
#include <memory>
#include <vector>

#include "core/geometry.hpp"
#include "core/robot.hpp"
#include "core/types.hpp"
#include "mpb/manager.hpp"
#include "mpb/scene.hpp"

namespace mpb::planning {

namespace {

coal::Vec3s center(const Sphere& sphere) {
  return {sphere.center[0], sphere.center[1], sphere.center[2]};
}

struct SphereCallback final : coal::CollisionCallBackBase {
  bool hit = false;

  void init() override { hit = false; }

  bool collide(coal::CollisionObject* first,
               coal::CollisionObject* second) override {
    const auto& a =
        static_cast<const coal::Sphere&>(*first->collisionGeometryPtr());
    const auto& b =
        static_cast<const coal::Sphere&>(*second->collisionGeometryPtr());
    const double radius = a.radius + b.radius;
    hit = (first->getTranslation() - second->getTranslation()).squaredNorm() <=
          radius * radius;
    return hit;
  }
};
}  // namespace

struct CoalChecker::Impl {
  std::vector<std::unique_ptr<coal::CollisionObject>> obstacles;
  std::array<std::unique_ptr<coal::CollisionObject>, kRobotSpheres> robot;
  std::unique_ptr<Manager> manager;

  explicit Impl(const std::vector<Sphere>& spheres) {
    std::vector<coal::CollisionObject*> pointers;
    obstacles.reserve(spheres.size());
    pointers.reserve(spheres.size());
    for (const auto& sphere : spheres) {
      obstacles.push_back(makeSphere(center(sphere), sphere.radius));
      pointers.push_back(obstacles.back().get());
    }

    manager = buildManager(ManagerType::TreeArray, pointers, HashConfig{});

    if (spheres.empty()) {
      return;
    }
    const auto model = robotSpheres(Configuration{});
    for (size_t i = 0; i < model.size(); ++i) {
      robot[i] = makeSphere(center(model[i]), model[i].radius);
    }
  }
};

CoalChecker::CoalChecker(const std::vector<Sphere>& obstacles)
    : impl_(std::make_unique<Impl>(obstacles)) {}

CoalChecker::~CoalChecker() = default;

bool CoalChecker::valid(const Configuration& configuration) {
  if (!withinBounds(configuration)) {
    return false;
  }

  const auto spheres = robotSpheres(configuration);
  for (const auto& [first, second] : selfCollisionPairs()) {
    if (spheresOverlap(spheres[first], spheres[second])) {
      return false;
    }
  }

  if (impl_->manager->empty()) {
    return true;
  }

  SphereCallback callback;
  for (size_t i = 0; i < spheres.size(); ++i) {
    auto* object = impl_->robot[i].get();
    object->setTranslation(center(spheres[i]));
    object->computeAABB();
    impl_->manager->collide(object, &callback);
    if (callback.hit) {
      return false;
    }
  }

  return true;
}

}  // namespace mpb::planning
