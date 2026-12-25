#include <nanobind/nanobind.h>
#include <nanobind/ndarray.h>
#include <nanobind/stl/tuple.h>
#include <vamp/collision/environment.hh>
#include "../centervox.hh"
#include <chrono>

using namespace centervox;

namespace nb = nanobind;
using Env = vamp::collision::Environment<float>;
using Input = nb::ndarray<nb::numpy, const float, nb::shape<-1,3>, nb::c_contig, nb::device::cpu>;
using Output = nb::ndarray<nb::numpy, float, nb::shape<-1,3>, nb::c_contig, nb::device::cpu>;
using Clock = std::chrono::steady_clock;

Output export_points(std::unique_ptr<Cloud> points) {
  auto *data = points.release();
  nb::capsule owner(data, [](void *p) noexcept { delete static_cast<Cloud*>(p); });
  return Output(data->data(), {data->size(),3}, owner);
}

auto build(Env &env, std::unique_ptr<Cloud> points, Clock::time_point start) {
  auto filtered = Clock::now();
  env.pointclouds_mvt.emplace_back(*points, .08f, lo, hi, .0025f);
  auto built = Clock::now();
  return std::make_tuple(export_points(std::move(points)),
                    std::chrono::duration_cast<std::chrono::nanoseconds>(filtered-start).count(),
                    std::chrono::duration_cast<std::chrono::nanoseconds>(built-filtered).count());
}

NB_MODULE(cv_ext, mod) {
  nb::class_<PandaFilter>(mod, "PandaFilter")
    .def(nb::init<>())
    .def("add", [](PandaFilter &batch, Env &env, const Input &input) {
      auto start = Clock::now();
      Cloud raw(input.shape(0));
      if (!raw.empty()) memcpy(raw.data(),input.data(),raw.size()*sizeof(Point));
      return build(env,std::make_unique<Cloud>(batch.run(raw)),start);
    }, nb::arg("env"), nb::arg("points").noconvert());
}
