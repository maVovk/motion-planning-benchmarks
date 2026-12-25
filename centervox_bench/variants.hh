#pragma once
#ifdef __AVX2__
#include <immintrin.h>
#endif

struct Stamped : Geometry {
  using Geometry::Geometry;
  struct Entry { Slot slot; uint32_t stamp; };
  static_assert(sizeof(Entry)==12);
  vector<Entry> grid;
  uint32_t frame = 0;

  Cloud run(const Cloud &pc) {
    grid.resize(cells);
    if (++frame==0) {
      for (auto &v : grid) v.stamp=0;
      frame=1;
    }
    Cloud result;
    result.reserve(min(pc.size(),size_t(cells/20)));
    visit(pc,[&](auto &p, unsigned a, unsigned b, unsigned c, unsigned key) {
      auto &v=grid[key];
      float x=p[0]-(-R+(a+.5f)*s), y=p[1]-(-R+(b+.5f)*s), z=p[2]-(-R+(c+.5f)*s);
      float d=x*x+y*y+z*z;
      if (v.stamp!=frame) {
        v.stamp=frame;
        v.slot={d,unsigned(result.size())};
        result.push_back(p);
      } else if (d<v.slot.dist) {
        v.slot.dist=d;
        result[v.slot.id]=p;
      }
    });
    return result;
  }
};

template<class First>
inline void update(Slot &v, float d, const P &p, Cloud &out, First first) {
  if (d<v.dist) {
    if (v.dist==INFINITY) {
      v.id=out.size();
      first();
      out.push_back(p);
    } else out[v.id]=p;
    v.dist=d;
  }
}

struct Blocks : Geometry {
  using Geometry::Geometry;
  using Block = array<Slot,512>;
  vector<unique_ptr<Block>> directory;
  vector<Slot*> touched;
  size_t bytes=0;

  Cloud run(const Cloud &pc) {
    unsigned n=(w+7)/8;
    directory.resize(n*n*n);
    Cloud result;
    result.reserve(min(pc.size(),size_t(cells/20)));
    visit(pc,[&](auto &p,unsigned a,unsigned b,unsigned c,unsigned) {
      auto &block=directory[((a>>3)*n+(b>>3))*n+(c>>3)];
      if (!block) {
        bytes+=sizeof(Block);
        if (bytes>64*1024*1024) throw runtime_error("превышен лимит памяти для блоков");
        block=make_unique<Block>();
        block->fill({INFINITY,0});
      }
      Slot &v=(*block)[(a&7)*64+(b&7)*8+(c&7)];
      float x=p[0]-(-R+(a+.5f)*s), y=p[1]-(-R+(b+.5f)*s), z=p[2]-(-R+(c+.5f)*s);
      update(v,x*x+y*y+z*z,p,result,[&]{ touched.push_back(&v); });
    });
    for (auto v : touched) v->dist=INFINITY;
    touched.clear();
    return result;
  }
};

#ifdef __AVX2__
// Из трёх регистров с тройками XYZ извлекаем одну координату для каждой из восьми точек.
template<int axis>
inline __m256 component(__m256 a,__m256 b,__m256 c) {
  auto idx=_mm256_add_epi32(_mm256_set1_epi32(axis),_mm256_setr_epi32(0,3,6,9,12,15,18,21));
  auto ab=_mm256_blendv_ps(_mm256_permutevar8x32_ps(a,idx),_mm256_permutevar8x32_ps(b,idx),
      _mm256_castsi256_ps(_mm256_cmpgt_epi32(idx,_mm256_set1_epi32(7))));
  return _mm256_blendv_ps(ab,_mm256_permutevar8x32_ps(c,idx),
      _mm256_castsi256_ps(_mm256_cmpgt_epi32(idx,_mm256_set1_epi32(15))));
}
#endif

struct Batch : Geometry {
  using Geometry::Geometry;
  Flat storage;
  Cloud run(const Cloud &pc) {
#ifndef __AVX2__
    return storage.run(pc,R,s);
#else
    Cloud result;
    result.reserve(min(pc.size(),size_t(cells/20)));
    filter<false>(pc,result);
    return result;
#endif
  }

#ifdef __AVX2__
  // Использовать только для буфера C++, в котором можно перезаписать исходные точки.
  void compact(Cloud &pc) {
    pc.resize(filter<true>(pc,pc));
  }

private:
  template<bool inplace>
  size_t filter(const Cloud &pc, Cloud &result) {
    auto &grid=storage.grid;
    auto &touched=storage.touched;
    grid.resize(cells,{INFINITY,0});
    unsigned count=0;
    auto put=[&](unsigned key,float d,const P &p) {
      if constexpr (inplace) {
        // До обработки точки i занято не более i ячеек. Записываем точки по порядку,
        // поэтому ни добавление, ни замена не затронут ещё не прочитанные данные.
        auto &slot=grid[key];
        if (d<slot.dist) {
          if (slot.dist==INFINITY) {
            touched.push_back(key);
            slot.id=count++;
          }
          result[slot.id]=p;
          slot.dist=d;
        }
      } else {
        update(grid[key],d,p,result,[&]{ touched.push_back(key); });
      }
    };
    auto width=_mm256_set1_epi32(w);
    auto coord=[&](__m256 x) {
      return _mm256_cvttps_epi32((x+_mm256_set1_ps(R))*_mm256_set1_ps(inv));
    };
    auto delta=[&](__m256 x,__m256i a) {
      return x-(_mm256_set1_ps(-R)+(_mm256_cvtepi32_ps(a)+_mm256_set1_ps(.5f))*_mm256_set1_ps(s));
    };
    size_t i=0;
    for (; i+8<=pc.size(); i+=8) {
      __m256 u[3];
      memcpy(u,&pc[i],sizeof(u));
      auto x=component<0>(u[0],u[1],u[2]), y=component<1>(u[0],u[1],u[2]), z=component<2>(u[0],u[1],u[2]);
      auto valid=_mm256_cmp_ps(x*x+y*y+z*z,_mm256_set1_ps(R*R),_CMP_LT_OQ);
      if (!_mm256_movemask_ps(valid)) continue;
      auto a=coord(x), b=coord(y), c=coord(z);
      auto largest=_mm256_max_epu32(a,_mm256_max_epu32(b,c));
      auto bounds=_mm256_cmpeq_epi32(_mm256_min_epu32(width,largest),width);
      unsigned mask=_mm256_movemask_ps(_mm256_andnot_ps(_mm256_castsi256_ps(bounds),valid));
      auto key=_mm256_add_epi32(_mm256_mullo_epi32(_mm256_add_epi32(_mm256_mullo_epi32(a,width),b),width),c);
      auto dx=delta(x,a), dy=delta(y,b), dz=delta(z,c);
      alignas(32) unsigned keys[8];
      alignas(32) float dist[8];
      memcpy(keys,&key,sizeof(key));
      _mm256_store_ps(dist,dx*dx+dy*dy+dz*dz);
      while (mask) {
        unsigned lane=__builtin_ctz(mask);
        put(keys[lane],dist[lane],pc[i+lane]);
        mask&=mask-1;
      }
    }
    for (; i<pc.size(); ++i) {
      auto [x,y,z]=pc[i];
      if (x*x+y*y+z*z>=R*R) continue;
      unsigned a=int((x+R)*inv), b=int((y+R)*inv), c=int((z+R)*inv);
      if (a>=w || b>=w || c>=w) continue;
      x-=-R+(a+.5f)*s;
      y-=-R+(b+.5f)*s;
      z-=-R+(c+.5f)*s;
      put((a*w+b)*w+c,x*x+y*y+z*z,pc[i]);
    }
    for (auto key : touched) grid[key].dist=INFINITY;
    touched.clear();
    return inplace ? count : result.size();
  }
#endif
};
