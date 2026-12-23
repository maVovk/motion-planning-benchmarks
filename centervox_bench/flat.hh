#pragma once
#include "base.hh"
#include "lazy.hh"
#include <chrono>
#include <fstream>
#include <random>
using namespace std;
using P = vamp::collision::Point;
using Cloud = vector<P>;
struct Slot {
  float dist;
  unsigned id;
};
struct Flat {
  vector<Slot> grid;
  vector<unsigned> touched;
  Cloud run(const Cloud &pc, float R, float s) {
    int w = ceil((2 * R) / s);
    float inv = 1.0 / s;
    grid.resize(w * w * w, {INFINITY, 0});
    Cloud result;
    result.reserve(min(pc.size(), size_t(w * w * w / 20)));
    for (auto &p : pc) {
      float x = p[0], y = p[1], z = p[2];
      if (x * x + y * y + z * z >= R * R)
        continue;
      unsigned a = int((x + R) * inv), b = int((y + R) * inv),
               c = int((z + R) * inv);
      if (a >= w || b >= w || c >= w)
        continue;
      unsigned key = (a * w + b) * w + c;
      auto &v = grid[key];
      float dx = x - (-R + (a + .5f) * s), dy = y - (-R + (b + .5f) * s),
            dz = z - (-R + (c + .5f) * s);
      float d = dx * dx + dy * dy + dz * dz;
      if (d < v.dist) {
        if (v.dist == INFINITY) {
          v.id = result.size();
          touched.push_back(key);
          result.push_back(p);
        } else
          result[v.id] = p;
        v.dist = d;
      }
    }
    for (auto k : touched)
      grid[k].dist = INFINITY;
    touched.clear();
    return result;
  }
};
