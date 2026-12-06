#include <algorithm>
#include <benchmark/benchmark.h>
#include <chrono>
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
#include <vamp/collision/validity.hh>
#include <vamp/vector.hh>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

// #define COLLISION_BENCH_COUNTS

bool spheresOverlap(double dx, double dy, double dz, double first_radius,
                    double second_radius) {
  const double radius_sum = first_radius + second_radius;
  const double distance_squared = std::fma(dx, dx, std::fma(dy, dy, dz * dz));
  return distance_squared < radius_sum * radius_sum;
}

struct Sphere {
  std::array<float, 3> center;
  float radius;

  bool collide(const Sphere &other) const {
    return spheresOverlap(static_cast<double>(center[0]) - other.center[0],
                          static_cast<double>(center[1]) - other.center[1],
                          static_cast<double>(center[2]) - other.center[2],
                          radius, other.radius);
  }
};

struct SceneConfig {
  float sphere_radius = 0.5f;
  float half_extent = 7.5f;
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

  virtual void setup(std::span<const Sphere> obstacles) = 0;
  virtual bool collides(const Sphere &query) = 0;
};

using CoalManager = coal::BroadPhaseCollisionManager;

std::unique_ptr<CoalManager> makeCoalManager(ManagerType type,
                                             const HashConfig &config) {
  switch (type) {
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
  case ManagerType::Naive:
  case ManagerType::Vamp:
    break;
  }
  throw std::invalid_argument{"Unknown Coal manager type"};
}

std::unique_ptr<coal::CollisionObject> makeCoalSphere(const Sphere &sphere) {
  const auto &[x, y, z] = sphere.center;
  return std::make_unique<coal::CollisionObject>(
      std::make_shared<coal::Sphere>(sphere.radius),
      coal::Transform3s(coal::Matrix3s::Identity(), coal::Vec3s(x, y, z)));
}

struct SphereCollisionCallback final : coal::CollisionCallBackBase {
  bool hit = false;

  explicit SphereCollisionCallback(std::size_t *tests = nullptr)
      : tests_(tests) {}

  void init() override {
    hit = false;
    if (tests_)
      *tests_ = 0;
  }

  bool collide(coal::CollisionObject *first,
               coal::CollisionObject *second) override {
    #ifdef COLLISION_BENCH_COUNTS
    if (tests_)
      ++*tests_;
    #endif
    if (hit)
      return hit;

    const auto &a =
        static_cast<const coal::Sphere &>(*first->collisionGeometryPtr());
    const auto &b =
        static_cast<const coal::Sphere &>(*second->collisionGeometryPtr());

    const coal::Vec3s delta =
        first->getTranslation() - second->getTranslation();
    hit = spheresOverlap(delta.x(), delta.y(), delta.z(), a.radius, b.radius);

    return hit;
  }

private:
  std::size_t *tests_;
};

class NaiveAdapter final : public CollisionManager {
public:
  void setup(std::span<const Sphere> obstacles) {
    obstacles_ = std::vector<Sphere>{obstacles.begin(), obstacles.end()};
  }

  bool collides(const Sphere &query) {
    for (const auto &sphere : obstacles_) {
      if (query.collide(sphere))
        return true;
    }

    return false;
  }

private:
  std::vector<Sphere> obstacles_;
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
    SphereCollisionCallback callback;
    manager_->collide(object.get(), &callback);
    return callback.hit;
  }

  const auto &arrayTree() const {
    return static_cast<const coal::DynamicAABBTreeArrayCollisionManager &>(
        *manager_);
  }

private:
  ManagerType type_;
  HashConfig config_;

  std::vector<std::unique_ptr<coal::CollisionObject>> objects_;
  std::unique_ptr<CoalManager> manager_;
};

class VampAdapter final : public CollisionManager {
public:
  void setup(std::span<const Sphere> obstacles) override {
    vamp::collision::Environment<float> input;
    input.spheres.reserve(obstacles.size());
    for (const auto &sphere : obstacles) {
      input.spheres.emplace_back(vamp::collision::factory::sphere::array(
          sphere.center, sphere.radius));
    }

    input.sort();

    constexpr auto width = vamp::FloatVectorWidth;
    Environment packed;
    packed.spheres.reserve((input.spheres.size() + width - 1) / width);
    for (std::size_t base = 0; base < input.spheres.size(); base += width) {
      std::array<float, width> x, y, z, radius, min_distance;
      for (std::size_t lane = 0; lane < width; ++lane) {
        const auto &sphere =
            input.spheres[std::min(base + lane, input.spheres.size() - 1)];
        x[lane] = sphere.x;
        y[lane] = sphere.y;
        z[lane] = sphere.z;
        radius[lane] = sphere.r;
        min_distance[lane] = sphere.min_distance;
      }

      auto &block = packed.spheres.emplace_back();
      block.x = Vector(x);
      block.y = Vector(y);
      block.z = Vector(z);
      block.r = Vector(radius);
      block.min_distance = Vector(min_distance);
    }
    environment_ = std::move(packed);
  }

  bool collides(const Sphere &query) override {
    const auto &[x, y, z] = query.center;
    // VAMP ищет корень через _mm_mul_ps(v, _mm_rsqrt_ps(v)) из-за чего страдает
    // точность. если задача полностью совпадать с наивным решением надо думать
    // над добавлением EPS к радиусу или собственной реализации поиска коллизий
    return vamp::sphere_environment_in_collision(environment_, x, y, z,
                                                 query.radius);
  }

  const auto &packedSpheres() const { return environment_.spheres; }

private:
  using Vector = vamp::FloatVector<vamp::FloatVectorWidth>;
  using Environment = vamp::collision::Environment<Vector>;
  Environment environment_;
};

using TreeNode = coal::DynamicAABBTreeArrayCollisionManager::DynamicAABBNode;

bool countTreeNodes(TreeNode *nodes, std::size_t id,
                    coal::CollisionObject *query,
                    SphereCollisionCallback &callback,
                    std::size_t &node_tests) {
  ++node_tests;
  const auto &node = nodes[id];
  const auto &aabb = query->getAABB();
  if (!node.bv.overlap(aabb))
    return false;

  if (node.isLeaf()) {
    return callback.collide(
        static_cast<coal::CollisionObject *>(node.data), query);
  }

  const auto first = coal::detail::implementation_array::select(
      aabb, node.children[0], node.children[1], nodes);
  return countTreeNodes(nodes, node.children[first], query, callback,
                        node_tests) ||
         countTreeNodes(nodes, node.children[1 - first], query, callback,
                        node_tests);
}

bool recordCollisionCounts(benchmark::State &state, ManagerType type,
                           CollisionManager &manager,
                           std::span<const Sphere> queries) {
  if (type == ManagerType::TreeArray) {
    const auto &tree_manager = static_cast<CoalAdapter &>(manager).arrayTree();
    const auto &tree = tree_manager.getTree();
    std::size_t node_tests = 0;
    std::size_t sphere_tests = 0;

    for (const auto &query : queries) {
      auto object = makeCoalSphere(query);
      std::size_t actual_tests = 0;
      SphereCollisionCallback actual(&actual_tests);
      tree_manager.collide(object.get(), &actual);

      std::size_t counted_tests = 0;
      SphereCollisionCallback counted(&counted_tests);
      if (!tree_manager.empty()) {
        countTreeNodes(tree.getNodes(), tree.getRoot(), object.get(), counted,
                       node_tests);
      }

      if (counted.hit != actual.hit || counted_tests != actual_tests)
        return false;

      sphere_tests += counted_tests;
    }

    state.counters["tree_nodes_tested"] = node_tests;
    state.counters["tree_sphere_tests"] = sphere_tests;
  } else if (type == ManagerType::Vamp) {
    using Vector = vamp::FloatVector<vamp::FloatVectorWidth>;
    auto &vamp_manager = static_cast<VampAdapter &>(manager);
    std::size_t radial_blocks = 0;
    std::size_t sphere_blocks = 0;

    for (const auto &query : queries) {
      const auto &[x, y, z] = query.center;
      const Vector sx(x), sy(y), sz(z), sr(query.radius);
      const auto max_extent =
          vamp::collision::sqrt(vamp::collision::dot_3(sx, sy, sz, sx, sy, sz)) +
          sr;

      bool hit = false;
      for (const auto &block : vamp_manager.packedSpheres()) {
        ++radial_blocks;
        if ((block.min_distance - max_extent).test_zero())
          break;

        ++sphere_blocks;
        if (!vamp::collision::sphere_sphere_sql2(block, sx, sy, sz, sr)
                 .test_zero()) {
          hit = true;
          break;
        }
      }

      if (hit != vamp_manager.collides(query))
        return false;
    }

    state.counters["vamp_radial_blocks"] = radial_blocks;
    state.counters["vamp_sphere_blocks"] = sphere_blocks;
  }

  if (type == ManagerType::TreeArray || type == ManagerType::Vamp) {
    state.counters["counted_queries"] = queries.size();
  }
  return true;
}

std::unique_ptr<CollisionManager> makeManager(ManagerType type,
                                              const HashConfig &config) {
  if (type == ManagerType::Naive) {
    return std::make_unique<NaiveAdapter>();
  } else if (type == ManagerType::Vamp) {
    return std::make_unique<VampAdapter>();
  }
  return std::make_unique<CoalAdapter>(type, config);
}

std::vector<Sphere> generateObstacles(std::size_t count,
                                      const SceneConfig &scene) {
  std::uniform_real_distribution<float> coord(-scene.half_extent,
                                              scene.half_extent);
  std::uniform_real_distribution<float> length(0.001, scene.sphere_radius);

  std::vector<Sphere> obstacles(count);

  std::seed_seq s{scene.seed, 1u};
  std::mt19937 random(s);

  for (auto &sphere : obstacles) {
    sphere.center[0] = coord(random);
    sphere.center[1] = coord(random);
    sphere.center[2] = coord(random);
    sphere.radius = length(random);
  }

  return obstacles;
}

std::vector<Sphere> generateQueries(std::span<const Sphere> obstacles,
                                    Workload workload, const SceneConfig &scene,
                                    const QueryConfig &query_config) {

  std::uniform_int_distribution<size_t> index(0, obstacles.size() - 1);
  std::uniform_real_distribution<float> coord(-scene.half_extent,
                                              scene.half_extent);
  std::uniform_real_distribution<float> length(0.001, scene.sphere_radius);

  std::vector<Sphere> queries(query_config.queries_per_workload);

  std::seed_seq s{scene.seed, 2u};
  std::mt19937 random(s);

  for (auto &query : queries) {
    query.center[0] = coord(random);
    query.center[1] = coord(random);
    query.center[2] = coord(random);
    query.radius = length(random);

    if (workload == Workload::Hit) {
      const Sphere &obstacle = obstacles[index(random)];
      query.center[0] = obstacle.center[0];
      query.center[1] = obstacle.center[1];
      query.center[2] = obstacle.center[2];
    } else if (workload == Workload::OutsideMiss) {
      query.center[0] = query_config.outside_x;
    }
  }

  return queries;
}

std::optional<size_t> validateQueries(CollisionManager &manager,
                                      std::span<const Sphere> obstacles,
                                      std::span<const Sphere> queries) {

  size_t hits = 0;

  for (const auto &query : queries) {
    bool actual_hit = false;

    for (const auto &obstacle : obstacles) {
      actual_hit |= query.collide(obstacle);
      if (actual_hit)
        break;
    }

    bool manager_hit = manager.collides(query);

    if (actual_hit != manager_hit) {
      std::cerr << "Naive approach and manager got different answers"
                << std::endl;
      return std::nullopt;
    }

    hits += actual_hit;
  }

  return hits;
}

void measureSetup(benchmark::State &state, CollisionManager &manager,
                  std::span<const Sphere> obstacles) {
  for (auto _ : state) {
    auto start = std::chrono::high_resolution_clock::now();

    manager.setup(obstacles);

    auto end = std::chrono::high_resolution_clock::now();
    auto elapsed_time =
        std::chrono::duration_cast<std::chrono::duration<double>>(end - start);
    state.SetIterationTime(elapsed_time.count());
  }
}

void measureQueries(benchmark::State &state, CollisionManager &manager,
                    std::span<const Sphere> queries) {
  for (auto _ : state) {
    auto start = std::chrono::high_resolution_clock::now();

    for (const auto &query : queries) {
      benchmark::DoNotOptimize(manager.collides(query));
    }

    auto end = std::chrono::high_resolution_clock::now();
    auto elapsed_time =
        std::chrono::duration_cast<std::chrono::duration<double>>(end - start);
    state.SetIterationTime(elapsed_time.count());
  }
  state.SetItemsProcessed(state.iterations() * queries.size());
}

struct MemoryMeasurement {
  std::size_t setup_peak_bytes;
  std::size_t query_peak_bytes;
};

int main(int argc, char **argv) {
  const SceneConfig scene;
  const HashConfig hash;
  const QueryConfig query_config;
  constexpr std::array scene_sizes{1, 10, 100, 1000, 10000};
  // constexpr std::array scene_sizes{ 1000, 5000, 10000, 50000, 100000};

  benchmark::Initialize(&argc, argv);
  if (benchmark::ReportUnrecognizedArguments(argc, argv)) {
    return 1;
  }

  std::vector<std::pair<ManagerType, std::string>> ManagersToCheck = {
      {ManagerType::Naive, "naive"},
      {ManagerType::TreeArray, "AABBTreeArray"},
      {ManagerType::Vamp, "vamp"}};

  std::vector<std::pair<Workload, std::string>> WorkloadsToRun = {
      // {Workload::OutsideMiss, "outside_miss"},
      // {Workload::Hit, "hit"},
      {Workload::Random, "random"}};

  for (const auto &[type, name] : ManagersToCheck) {
    // auto *setup = benchmark::RegisterBenchmark(
    //     std::string("initialize/") + name,
    //     [type, scene, hash](benchmark::State &state) {
    //       const auto obstacles = generateObstacles(state.range(0), scene);
    //       auto manager = makeManager(type, hash);
    //       measureSetup(state, *manager, obstacles);
    //     });

    // setup->Unit(benchmark::kMicrosecond);
    // setup->UseManualTime();
    // for (const auto size : scene_sizes) {
    //   setup->Arg(size);
    // }

    for (const auto &[workload, workload_name] : WorkloadsToRun) {
      auto *collision = benchmark::RegisterBenchmark(
          std::string("collision/") + name + '/' + workload_name,
          [type, workload, scene, hash, query_config](benchmark::State &state) {
            const auto obstacles = generateObstacles(state.range(0), scene);
            const auto queries =
                generateQueries(obstacles, workload, scene, query_config);

            auto manager = makeManager(type, hash);
            manager->setup(obstacles);

            std::optional<size_t> hits =
                validateQueries(*manager, obstacles, queries);

            if (!hits) {
              state.SkipWithError("Validation failed");
              return;
            }

            state.counters["hit_rate"] =
                static_cast<double>(*hits) / queries.size();
#ifdef COLLISION_BENCH_COUNTS
            if (!recordCollisionCounts(state, type, *manager, queries)) {
              state.SkipWithError("Collision counters disagreed with the manager");
              return;
            }
#endif
            measureQueries(state, *manager, queries);
          });

      collision->Unit(benchmark::kMicrosecond);
      collision->UseManualTime();

      for (const auto size : scene_sizes) {
        collision->Arg(size);
      }
    }
  }

  benchmark::RunSpecifiedBenchmarks();
  benchmark::Shutdown();

  return 0;
}
