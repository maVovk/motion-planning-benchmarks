#include "flat.hh"
int main(int argc, char **argv) {
  if (argc < 2)
    return 1;
  Flat flat;
  cout << "scene,raw,filtered,upstream_us,lazy_us,fresh_us,reused_us\n";
  for (int i = 1; i < argc; i++) {
    ifstream f(argv[i], ios::binary | ios::ate);
    if (!f || f.tellg() <= 0 || f.tellg() % 12)
      return 1;
    Cloud pc(f.tellg() / 12);
    f.seekg(0);
    if (!f.read((char *)pc.data(), 12 * pc.size()))
      return 1;
    float r = 1.19f, s = .031f;
    P lo{-r, -r, -r}, hi{r, r, r};
    auto run = [&](int m) {
      if (!m)
        return vamp::collision::filter_pointcloud_centervox(pc, s, r, P{}, lo,
                                                            hi);
      if (m == 1)
        return lazy::filter_pointcloud_centervox(pc, s, r, P{}, lo, hi);
      if (m == 2)
        return Flat{}.run(pc, r, s);
      return flat.run(pc, r, s);
    };
    auto ref = run(0);
    vector<double> ts[4];
    for (int j = -1; j < 8; ++j)
      for (int k = 0; k < 4; ++k) {
        int m = (j + 4 + k + i) % 4;
        auto t = chrono::steady_clock::now();
        auto out = run(m);
        double us =
            chrono::duration<double, micro>(chrono::steady_clock::now() - t)
                .count();
        if (out.size() != ref.size() ||
            (!out.empty() && memcmp(ref.data(), out.data(), 12 * out.size()))) {
          cerr << argv[i] << " расхождение в методе " << m << endl;
          return 2;
        }
        if (j >= 0)
          ts[m].push_back(us);
      }
    cout << argv[i] << "," << pc.size() << "," << ref.size();
    for (auto &v : ts) {
      sort(v.begin(), v.end());
      cout << "," << (v[3] + v[4]) / 2;
    }
    cout << endl;
  }
}
