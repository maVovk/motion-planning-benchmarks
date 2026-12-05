#include <benchmark/benchmark.h>
#include <coal/broadphase/broadphase_SSaP.h>
#include <coal/broadphase/broadphase_SaP.h>
#include <coal/broadphase/broadphase_bruteforce.h>
#include <coal/broadphase/broadphase_callbacks.h>
#include <coal/broadphase/broadphase_collision_manager.h>
#include <coal/broadphase/broadphase_dynamic_AABB_tree.h>
#include <coal/broadphase/broadphase_dynamic_AABB_tree_array.h>
#include <coal/broadphase/broadphase_interval_tree.h>
#include <coal/broadphase/broadphase_spatialhash.h>
#include <coal/collision.h>
#include <coal/collision_object.h>
#include <coal/data_types.h>
#include <coal/math/transform.h>
#include <coal/shape/geometric_shapes.h>
#include <random>
#include <vamp/collision/environment.hh>
#include <vamp/collision/factory.hh>
#include <vamp/vector.hh>

#include <array>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <iostream>
#include <memory>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

static std::mt19937 rng;

struct Sphere {
  std::array<float, 3> center;
  float radius;
};

struct SceneConfig {
  float sphere_radius = 0.25f;
  float half_extent = 10.0f;
  std::uint32_t seed = 42;
};

struct HashConfig {
  double cell_size = 0.5;
  double half_extent = 32.0;
  std::uint32_t table_size = 10007;
};

struct QueryConfig {
  float outside_x = 30.0f;
  std::size_t queries_per_workload = 128;
};

enum class ManagerType {
  Naive,
  SaP,
  SSaP,
  IntervalTree,
  Tree,
  TreeArray,
  Hash,
  Vamp
};
constexpr std::array kManagers{
    std::pair{ManagerType::Naive, "naive"},
    std::pair{ManagerType::SaP, "sap"},
    std::pair{ManagerType::SSaP, "ssap"},
    std::pair{ManagerType::IntervalTree, "interval"},
    std::pair{ManagerType::Tree, "tree"},
    std::pair{ManagerType::TreeArray, "tree_array"},
    std::pair{ManagerType::Hash, "hash"},
    std::pair{ManagerType::Vamp, "vamp"},
};

enum class Workload { OutsideMiss, Hit, Random };
constexpr std::array kWorkloads{
    std::pair{Workload::OutsideMiss, "outside_miss"},
    std::pair{Workload::Hit, "hit"},
    std::pair{Workload::Random, "random"},
};

class CollisionManager {
public:
  virtual ~CollisionManager() = default;
  // Call setup before running queries.
  virtual void setup(std::span<const Sphere> obstacles) = 0;
  virtual bool collides(const Sphere &query) = 0;
};

using CoalManager = coal::BroadPhaseCollisionManager;

std::unique_ptr<CoalManager> makeCoalManager(ManagerType type,
                                             const HashConfig &config) {
  switch (type) {
  case ManagerType::Naive:
    return std::make_unique<coal::NaiveCollisionManager>();
  case ManagerType::SaP:
    return std::make_unique<coal::SaPCollisionManager>();
  case ManagerType::SSaP:
    return std::make_unique<coal::SSaPCollisionManager>();
  case ManagerType::IntervalTree:
    return std::make_unique<coal::IntervalTreeCollisionManager>();
  case ManagerType::Tree:
    return std::make_unique<coal::DynamicAABBTreeCollisionManager>();
  case ManagerType::TreeArray:
    return std::make_unique<coal::DynamicAABBTreeArrayCollisionManager>();
  case ManagerType::Hash:
    return std::make_unique<coal::SpatialHashingCollisionManager<>>(
        config.cell_size, coal::Vec3s::Constant(-config.half_extent),
        coal::Vec3s::Constant(config.half_extent), config.table_size);
  case ManagerType::Vamp:
    throw std::runtime_error{"VAMP Manager is not implemented yet."};
  }
  throw std::invalid_argument{"Unknown Coal manager type"};
}

std::unique_ptr<coal::CollisionObject> makeCoalSphere(const Sphere &sphere) {
  const auto &[x, y, z] = sphere.center;
  return std::make_unique<coal::CollisionObject>(
      std::make_shared<coal::Sphere>(sphere.radius),
      coal::Transform3s(coal::Matrix3s::Identity(), coal::Vec3s(x, y, z)));
}

// bool spheresCollide()

struct CollisionCallback : coal::CollisionCallBackBase {
  CollisionCallback() {
    request.num_max_contacts = 1;
    request.enable_contact = false;
  }

  bool collide(coal::CollisionObject *first,
               coal::CollisionObject *second) override {
    result.clear();
    coal::collide(first, second, request, result);
    return result.isCollision();
  }

  coal::CollisionRequest request;
  coal::CollisionResult result;
};

class CoalAdapter final : public CollisionManager {
public:
  CoalAdapter(ManagerType type, const HashConfig &config)
      : type_(type), config_(config) {}

  void setup(std::span<const Sphere> obstacles) override {
    std::vector<std::unique_ptr<coal::CollisionObject>> objects;
    std::vector<coal::CollisionObject *> pointers;
    objects.reserve(obstacles.size());
    pointers.reserve(obstacles.size());

    for (const auto &obstacle : obstacles) {
      objects.push_back(makeCoalSphere(obstacle));
      pointers.push_back(objects.back().get());
    }

    auto manager = makeCoalManager(type_, config_);
    manager->registerObjects(pointers);
    manager->setup();

    manager_ = std::move(manager);
    objects_ = std::move(objects);
  }

  bool collides(const Sphere &query) override {
    auto object = makeCoalSphere(query);
    CollisionCallback callback;
    manager_->collide(object.get(), &callback);
    return callback.result.isCollision();
  }

private:
  ManagerType type_;
  HashConfig config_;
  // Coal keeps pointers to the obstacles, so destroy the manager first.
  std::vector<std::unique_ptr<coal::CollisionObject>> objects_;
  std::unique_ptr<CoalManager> manager_;
};

class VampAdapter final : public CollisionManager {
public:
  void setup(std::span<const Sphere> obstacles) override {
    vamp::collision::Environment<float> input;
    for (const auto &sphere : obstacles) {
      input.spheres.emplace_back(vamp::collision::factory::sphere::array(
          sphere.center, sphere.radius));
    }
    input.sort();
    environment_ = Environment(input);
  }

  bool collides(const Sphere &query) override {
    // TODO: Check the query sphere against the packed VAMP environment.
    throw std::runtime_error{"VampAdapter::collides is not implemented"};
  }

private:
  using Environment = vamp::collision::Environment<vamp::FloatVector<>>;
  Environment environment_;
};

std::unique_ptr<CollisionManager> makeManager(ManagerType type,
                                              const HashConfig &config) {
  if (type == ManagerType::Vamp) {
    return std::make_unique<VampAdapter>();
  }
  return std::make_unique<CoalAdapter>(type, config);
}

std::vector<Sphere> generateObstacles(std::size_t count,
                                      const SceneConfig &scene) {

  std::uniform_real_distribution<float> coord(-scene.half_extent, scene.half_extent);
  std::uniform_real_distribution<float> length(0.001, scene.sphere_radius);

  std::vector<Sphere> obstacles(count);

  for (auto& sphere : obstacles) {
    sphere.center[0] = coord(rng);
    sphere.center[1] = coord(rng);
    sphere.center[2] = coord(rng);
    sphere.radius = length(rng);
  }

  return obstacles;
}

std::vector<Sphere> generateQueries(std::span<const Sphere> obstacles,
                                    Workload workload, const SceneConfig &scene,
                                    const QueryConfig &query_config) {
  // TODO: Generate hit, outside-miss, and random queries.
  throw std::runtime_error{"generateQueries is not implemented"};
}

void validateQueries(CollisionManager &manager,
                     std::span<const Sphere> obstacles,
                     std::span<const Sphere> queries) {
  // TODO: Compare the manager's answers with a shared reference outside timing.
  throw std::runtime_error{"validateQueries is not implemented"};
}

void measureSetup(benchmark::State &state, CollisionManager &manager,
                  std::span<const Sphere> obstacles) {
  // TODO: Time manager setup independently of obstacle generation.
  throw std::runtime_error{"measureSetup is not implemented"};
}

void measureQueries(benchmark::State &state, CollisionManager &manager,
                    std::span<const Sphere> queries) {
  // TODO: Time the query batch against the prepared manager.
  throw std::runtime_error{"measureQueries is not implemented"};
}

struct MemoryMeasurement {
  std::size_t setup_peak_bytes;
  std::size_t query_peak_bytes;
};

MemoryMeasurement measureMemory(CollisionManager &manager,
                                std::span<const Sphere> obstacles,
                                std::span<const Sphere> queries) {
  // TODO: Measure peak memory separately during setup and querying.
  throw std::runtime_error{"measureMemory is not implemented"};
}

int main(int argc, char **argv) {
  const SceneConfig scene;
  const HashConfig hash;
  const QueryConfig query_config;
  constexpr std::array scene_sizes{1, 10, 100, 1000, 10000};

  benchmark::Initialize(&argc, argv);
  if (benchmark::ReportUnrecognizedArguments(argc, argv)) {
    return 1;
  }

  rng = std::mt19937(scene.seed);

  for (const auto &[type, name] : kManagers) {
    auto *setup = benchmark::RegisterBenchmark(
        std::string("initialize/") + name,
        [type, scene, hash](benchmark::State &state) {
          const auto obstacles = generateObstacles(state.range(0), scene);
          auto manager = makeManager(type, hash);
          measureSetup(state, *manager, obstacles);
        });
    
    setup->Unit(benchmark::kMicrosecond);
    for (const auto size : scene_sizes) {
      setup->Arg(size);
    }

    for (const auto &[workload, workload_name] : kWorkloads) {
      auto *collision = benchmark::RegisterBenchmark(
          std::string("collision/") + name + '/' + workload_name,
          [type, workload, scene, hash, query_config](benchmark::State &state) {
            const auto obstacles = generateObstacles(state.range(0), scene);
            const auto queries =
                generateQueries(obstacles, workload, scene, query_config);

            auto manager = makeManager(type, hash);
            manager->setup(obstacles);

            validateQueries(*manager, obstacles, queries);
            measureQueries(state, *manager, queries);
          });

      collision->Unit(benchmark::kMicrosecond);

      for (const auto size : scene_sizes) {
        collision->Arg(size);
      }
    }
  }

  benchmark::RunSpecifiedBenchmarks();
  benchmark::Shutdown();

  return 0;
}
