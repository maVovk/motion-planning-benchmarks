#include "centervox.hh"
#include <chrono>
#include <fstream>
#include <iostream>
#include <random>
#include <vamp/collision/filter_centervox.hh>
#include <vamp/collision/mvt.hh>

using namespace centervox;
using Clock = std::chrono::steady_clock;
using Micros = std::chrono::duration<double, std::micro>;

struct Scene {
  Cloud points, reference;
  std::array<double, 4> times[2][2];  // Метод, этап, номер прохода.
};

Cloud baseline(const Cloud &points) {
  return vamp::collision::filter_pointcloud_centervox(points, s, R, Point{}, lo, hi);
}

int main(int argc, char **argv) {
  if (argc != 701) throw std::runtime_error("Ожидалось 700 сцен Panda");
  std::vector<Scene> scenes;
  for (int i = 1; i < argc; ++i) {
    std::ifstream file(argv[i], std::ios::binary | std::ios::ate);
    auto bytes = file.tellg();
    if (bytes <= 0 || bytes % sizeof(Point)) throw std::runtime_error(argv[i]);
    Cloud points(bytes / sizeof(Point));
    file.seekg(0);
    if (!file.read(reinterpret_cast<char*>(points.data()), bytes)) throw std::runtime_error(argv[i]);
    auto reference = baseline(points);
    scenes.push_back({std::move(points), std::move(reference), {}});
  }

  PandaFilter filter;
  filter.run(scenes.front().points);
  for (int pass = 0; pass < 4; ++pass) {
    std::shuffle(scenes.begin(), scenes.end(), std::mt19937(42 + pass));
    for (int method : {pass % 2, 1 - pass % 2}) {
      for (auto &scene : scenes) {
        auto start = Clock::now();
        auto out = method ? filter.run(scene.points) : baseline(scene.points);
        auto filtered = Clock::now();
        vamp::collision::MVT tree(out, .08f, lo, hi, .0025f);
        auto built = Clock::now();
        scene.times[method][0][pass] = Micros(filtered - start).count();
        scene.times[method][1][pass] = Micros(built - start).count();
        if (out.size() != scene.reference.size() || (!out.empty() &&
            std::memcmp(out.data(), scene.reference.data(), out.size() * sizeof(Point))))
          throw std::runtime_error("Точки или их порядок не совпали с VAMP");
      }
    }
  }

  for (int stage : {0, 1}) {
    double sum[2]{};
    int wins = 0;
    for (auto &scene : scenes) {
      double median[2];
      for (int method : {0, 1}) {
        auto &t = scene.times[method][stage];
        std::sort(t.begin(), t.end());
        median[method] = (t[1] + t[2]) / 2;
        sum[method] += median[method];
      }
      wins += median[1] < median[0];
    }
    std::cout << (stage ? "Фильтрация и MVT" : "Фильтрация") << " — "
              << sum[0]/scenes.size() << " → " << sum[1]/scenes.size() << " мкс, ускорение "
              << sum[0]/sum[1] << "×, быстрее в " << wins << " из " << scenes.size() << " сцен\n";
  }
}
