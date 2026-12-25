#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <immintrin.h>
#include <vector>

namespace centervox {
using Point = std::array<float, 3>;
using Cloud = std::vector<Point>;
static_assert(sizeof(Point) == 3 * sizeof(float));

// Геометрия рабочей области Panda.
constexpr float R = 1.19f, s = .031f, inv = 1.0 / s;
constexpr unsigned w = 77;
static_assert((w - 1) * s < 2 * R && w * s >= 2 * R);
constexpr Point lo{-R, -R, -R}, hi{R, R, R};

// Из трёх регистров с тройками XYZ извлекаем одну координату для каждой из восьми точек.
template<int axis>
inline __m256 component(__m256 a, __m256 b, __m256 c) {
  auto idx = _mm256_add_epi32(_mm256_set1_epi32(axis), _mm256_setr_epi32(0, 3, 6, 9, 12, 15, 18, 21));
  auto ab = _mm256_blendv_ps(_mm256_permutevar8x32_ps(a, idx), _mm256_permutevar8x32_ps(b, idx),
      _mm256_castsi256_ps(_mm256_cmpgt_epi32(idx, _mm256_set1_epi32(7))));
  return _mm256_blendv_ps(ab, _mm256_permutevar8x32_ps(c, idx),
      _mm256_castsi256_ps(_mm256_cmpgt_epi32(idx, _mm256_set1_epi32(15))));
}

class PandaFilter {
  struct Slot { float dist = INFINITY; unsigned id = 0; };
  std::vector<Slot> grid = std::vector<Slot>(w*w*w);
  std::vector<unsigned> touched;

public:
  Cloud run(const Cloud &pc) {
    Cloud result;
    result.reserve(std::min(pc.size(), grid.size()/20));
    auto put = [&](unsigned key, float d, const Point &p) {
      auto &slot = grid[key];
      if (d >= slot.dist) return;  // При равенстве оставляем первую точку.
      if (slot.dist == INFINITY) {
        touched.push_back(key);
        slot.id = result.size();
        result.push_back(p);
      } else {
        result[slot.id] = p;
      }
      slot.dist = d;
    };

    auto width = _mm256_set1_epi32(w);
    auto coord = [&](__m256 x) {
      return _mm256_cvttps_epi32((x+_mm256_set1_ps(R))*_mm256_set1_ps(inv));
    };
    auto delta = [&](__m256 x, __m256i a) {
      return x-(_mm256_set1_ps(-R)+(_mm256_cvtepi32_ps(a)+_mm256_set1_ps(.5f))*_mm256_set1_ps(s));
    };
    std::size_t i = 0;
    for (; i+8<=pc.size(); i+=8) {
      __m256 u[3];
      memcpy(u, &pc[i], sizeof(u));
      auto x = component<0>(u[0], u[1], u[2]);
      auto y = component<1>(u[0], u[1], u[2]);
      auto z = component<2>(u[0], u[1], u[2]);
      auto valid = _mm256_cmp_ps(x*x+y*y+z*z, _mm256_set1_ps(R*R), _CMP_LT_OQ);
      if (!_mm256_movemask_ps(valid)) continue;
      auto a = coord(x), b = coord(y), c = coord(z);
      auto largest = _mm256_max_epu32(a, _mm256_max_epu32(b, c));
      auto bounds = _mm256_cmpeq_epi32(_mm256_min_epu32(width, largest), width);
      unsigned mask = _mm256_movemask_ps(_mm256_andnot_ps(_mm256_castsi256_ps(bounds), valid));
      auto row = _mm256_add_epi32(_mm256_mullo_epi32(a, width), b);
      auto key = _mm256_add_epi32(_mm256_mullo_epi32(row, width), c);
      auto dx = delta(x, a), dy = delta(y, b), dz = delta(z, c);
      alignas(32) unsigned keys[8];
      alignas(32) float dist[8];
      memcpy(keys, &key, sizeof(key));
      _mm256_store_ps(dist, dx*dx+dy*dy+dz*dz);
      // Обновляем воксели в порядке входных точек, включая совпадения внутри восьмёрки.
      while (mask) {
        unsigned lane = __builtin_ctz(mask);
        put(keys[lane], dist[lane], pc[i+lane]);
        mask&=mask-1;
      }
    }
    for (; i<pc.size(); ++i) {
      auto [x, y, z]=pc[i];
      if (!(x*x + y*y + z*z < R*R)) continue;
      unsigned a = int((x+R)*inv), b = int((y+R)*inv), c = int((z+R)*inv);
      if (a>=w || b>=w || c>=w) continue;
      x -= -R + (a + .5f) * s;
      y -= -R + (b + .5f) * s;
      z -= -R + (c + .5f) * s;
      put((a*w+b)*w+c, x*x+y*y+z*z, pc[i]);
    }
    for (auto key : touched) grid[key].dist = INFINITY;
    touched.clear();
    return result;
  }
};
}  // namespace centervox
