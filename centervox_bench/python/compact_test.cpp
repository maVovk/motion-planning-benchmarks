#include "../filters.hh"
#include <cassert>

// Запускайте отдельно от Python с AddressSanitizer и UndefinedBehaviorSanitizer.
int main() {
  Batch worker(.031f);
  mt19937 gen(37);
  uniform_real_distribution<float> d(-1.3f,1.3f);
  for (size_t n : {0, 1, 7, 8, 9, 15, 16, 17, 10001, 0, 210000}) {
    Cloud input(n);
    for (size_t i=0; i<n; ++i)
      input[i] = i%3 ? P{d(gen),d(gen),d(gen)} : P{.001f*d(gen),0,0};
    auto ref = worker.reference(input);
    auto normal = worker.run(input);
    auto *before = input.data();
    worker.compact(input);
    assert(input.data()==before);
    for (auto *out : {&input,&normal}) {
      assert(out->size()==ref.size());
      assert(ref.empty() || !memcmp(out->data(),ref.data(),ref.size()*sizeof(P)));
    }
  }
}
