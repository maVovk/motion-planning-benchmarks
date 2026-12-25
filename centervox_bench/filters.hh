#pragma once
#include "flat.hh"
#include <stdexcept>
#include <type_traits>
#include <unordered_map>

using Filter = vamp::collision::CenterSelectiveVoxelFilter;
using Voxel = vamp::collision::Voxel;
static_assert(is_trivially_destructible_v<Voxel> && sizeof(P) == 12 && sizeof(Slot) == 8);
constexpr float R = 1.19f;
constexpr P lo{-R,-R,-R}, hi{R,R,R};

struct Geometry {
  float s, inv;
  unsigned w, cells;
  explicit Geometry(float size) : s(size), inv(1.0 / s), w(ceil(2 * R / s)), cells(w*w*w) {}

  template<class Insert>
  void visit(const Cloud &pc, Insert insert) const {
    for (auto &p : pc) {
      float x=p[0], y=p[1], z=p[2];
      if (x*x + y*y + z*z >= R*R) continue;
      unsigned a=int((x+R)*inv), b=int((y+R)*inv), c=int((z+R)*inv);
      if (a<w && b<w && c<w) insert(p,a,b,c,(a*w+b)*w+c);
    }
  }

  Cloud reference(const Cloud &pc) const {
    unordered_map<unsigned, unsigned> index;
    vector<Voxel> pool;
    visit(pc, [&](auto &p, unsigned a, unsigned b, unsigned c, unsigned key) {
      auto [it, fresh] = index.emplace(key, pool.size());
      if (fresh) pool.emplace_back().set_voxel_center(a,b,c,s,lo);
      pool[it->second].try_insert(p);
    });
    Cloud out;
    for (auto &v : pool) out.push_back(v.stored_point);
    return out;
  }
};

#include "variants.hh"

struct Worker : Geometry {
  Filter f;
  Flat flat;
  Stamped stamped;
  Batch batch;
  Blocks blocks;
  vector<uint32_t> index, touched;

  explicit Worker(float size) : Geometry(size), f(s,R,P{},lo,hi), stamped(s), batch(s), blocks(s) {}

  Cloud hierarchy(const Cloud &pc) {
    f.hierarchy_pool_used = f.allocated_voxel_count = 0;
    f.x_level_table_offset = Filter::NULL_OFFSET;
    if (!f.allocate_table(f.x_level_table_offset)) throw runtime_error("не удалось выделить память для корневой таблицы");
    for (auto &p : pc) f.try_insert_point(p);
    return f.extract_points();
  }

  Cloud dense(const Cloud &pc) {
    index.resize(cells, Filter::NULL_OFFSET);
    f.allocated_voxel_count = 0;
    visit(pc, [&](auto &p, unsigned a, unsigned b, unsigned c, unsigned key) {
      auto &id = index[key];
      if (id == Filter::NULL_OFFSET) {
        if (f.allocated_voxel_count >= f.voxel_pool_size) throw runtime_error("пул вокселей плотной сетки заполнен");
        id = f.allocated_voxel_count++;
        touched.push_back(key);
        auto v = new(&f.voxel_pool[id]) Voxel();
        v->set_voxel_center(a,b,c,s,lo);
      }
      f.voxel_pool[id].try_insert(p);
    });
    for (auto key : touched) index[key] = Filter::NULL_OFFSET;
    touched.clear();
    return f.extract_points();
  }

  Cloud run(string_view method, const Cloud &pc) {
    if (method=="H0") return vamp::collision::filter_pointcloud_centervox(pc,s,R,P{},lo,hi);
#ifdef PIPELINE
    if (method=="HF") {
      Filter fresh(s,R,P{},lo,hi);
      for (auto &p : pc) fresh.try_insert_point(p);
      return fresh.extract_points();
    }
#endif
    if (method=="H1") return hierarchy(pc);
    if (method=="F0") return Flat{}.run(pc,R,s);
    if (method=="F1") return flat.run(pc,R,s);
    if (method=="D") return dense(pc);
    if (method=="G") return stamped.run(pc);
    if (method=="V") return batch.run(pc);
    if (method=="B") return blocks.run(pc);
    throw runtime_error("неизвестный метод");
  }
};
