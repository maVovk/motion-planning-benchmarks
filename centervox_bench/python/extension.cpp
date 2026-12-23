#include <nanobind/nanobind.h>
#include <nanobind/ndarray.h>
#include <nanobind/stl/tuple.h>
#include <vamp/collision/environment.hh>
#include "../filters.hh"

namespace nb = nanobind;
using Env = vamp::collision::Environment<float>;
using Input = nb::ndarray<nb::numpy, const float, nb::shape<-1,3>, nb::c_contig, nb::device::cpu>;
using Output = nb::ndarray<nb::numpy, float, nb::shape<-1,3>, nb::c_contig, nb::device::cpu>;
using Clock = chrono::steady_clock;

Output export_points(unique_ptr<Cloud> points) {
  auto *data = points.release();
  nb::capsule owner(data, [](void *p) noexcept { delete static_cast<Cloud*>(p); });
  return Output(data->data(), {data->size(),3}, owner);
}

auto build(Env &env, unique_ptr<Cloud> points, Clock::time_point start) {
  auto filtered = Clock::now();
  env.pointclouds_mvt.emplace_back(*points, .08f, lo, hi, .0025f);
  auto built = Clock::now();
  return std::make_tuple(export_points(std::move(points)),
                    chrono::duration_cast<chrono::nanoseconds>(filtered-start).count(),
                    chrono::duration_cast<chrono::nanoseconds>(built-filtered).count());
}

struct PandaFilter : Batch {
  PandaFilter() : Batch(.031f) {}
};

NB_MODULE(cv_ext, mod) {
  nb::class_<PandaFilter>(mod, "PandaFilter")
    .def(nb::init<>())
    .def("add", [](PandaFilter &batch, Env &env, const Input &input) {
      auto start = Clock::now();
      Cloud raw(input.shape(0));
      if (!raw.empty()) memcpy(raw.data(),input.data(),raw.size()*sizeof(P));
      return build(env,make_unique<Cloud>(batch.run(raw)),start);
    }, nb::arg("env"), nb::arg("points").noconvert())
    .def("add_compact", [](PandaFilter &batch, Env &env, const Input &input) {
      auto start = Clock::now();
      auto raw = make_unique<Cloud>(input.shape(0));
      if (!raw->empty()) memcpy(raw->data(),input.data(),raw->size()*sizeof(P));
      batch.compact(*raw);
      return build(env,std::move(raw),start);
    }, nb::arg("env"), nb::arg("points").noconvert());
}
