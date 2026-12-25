#include "filters.hh"
#ifdef PIPELINE
#include <vamp/collision/mvt.hh>
#endif
#include <numeric>
#include <sstream>
#include <unistd.h>

// Синхронизируемся с perf --control=fd:3,4, чтобы исключить загрузку данных из профиля.
void counters(string command) {
  char ack[16];
  if (write(3,command.data(),command.size())!=ssize_t(command.size()) ||
      read(4,ack,sizeof(ack))<3 || memcmp(ack,"ack",3)) throw runtime_error("ошибка управления perf");
}

struct Scene {
  string name;
  Cloud pc, ref;
  bool overflow = false;
};

void check(const Scene &x, string_view method, const Cloud &out) {
  if (out.size()==x.ref.size() && (out.empty() ||
      !memcmp(out.data(),x.ref.data(),out.size()*sizeof(P)))) return;
  size_t i=0;
  while (i<min(out.size(),x.ref.size()) && !memcmp(&out[i],&x.ref[i],sizeof(P))) ++i;
  cerr << x.name << " расхождение в методе " << method << " на позиции " << i << endl;
  throw runtime_error("выбранные точки не совпадают");
}

void validate(Scene &x, Worker &worker) {
  ostringstream errors;
  auto old = cerr.rdbuf(errors.rdbuf());
  x.ref = worker.run("H0",x.pc);
  cerr.rdbuf(old);
  if (!errors.str().empty()) {
    x.overflow=true;
    cerr << x.name << " вариант H0 исключён из-за ошибки " << errors.str().substr(0,30) << endl;
    x.ref=worker.reference(x.pc);
  }
}

void test(const vector<string> &methods, float s) {
  Worker worker(s);
  float c = -R + 38.5f*s, edge = -R + 38*s;
  Cloud a{{c+.011f,c,c},{c+.008f,c,c},{c+.001f,c,c},{c-.001f,c,c},
          {c-.001f,c,c},{R,0,0},{nextafterf(R,0),0,0},{-R,0,0},
          {edge,0,0},{nextafterf(edge,-INFINITY),0,0},{nextafterf(edge,INFINITY),0,0}};
  worker.stamped.run(a);
  worker.stamped.frame=UINT32_MAX;
  Scene wrap{"wrap",a,worker.reference(a)};
  check(wrap,"G",worker.stamped.run(a));
  if (worker.stamped.frame!=1) throw runtime_error("после переполнения счётчик поколений не вернулся к единице");
  Cloud b{{-.7f,0,0},{.4f,0,0}};
  for (auto pc : {a,b,Cloud{},a,Cloud{{c,c,c}},a}) {
    Scene x{"test",pc,{}};
    validate(x,worker);
    check(x,"reference",worker.reference(pc));
    for (auto &m : methods) check(x,m,worker.run(m,pc));
  }
}

using Clock = chrono::steady_clock;
int main(int argc, char **argv) {
  if (argc<5) return 1;
  string mode=argv[1];
  int mm=stoi(argv[2]);
  if (mm!=10 && mm!=20 && mm!=31) throw runtime_error("допустимые размеры вокселя — 10, 20 или 31 мм");
  float s=mm/1000.f;
  vector<string> methods;
  istringstream list(argv[3]);
  for (string m; getline(list,m,',');) methods.push_back(m);
  bool profile=mode=="profile";
  if (!profile) test(methods,s);
  Worker worker(s);
  vector<Scene> scenes;
  for (int i=4; i<argc; ++i) {
    ifstream f(argv[i],ios::binary|ios::ate);
    if (!f || f.tellg()<=0 || f.tellg()%12) throw runtime_error(argv[i]);
    Scene x{argv[i], Cloud(f.tellg()/12), {}};
    f.seekg(0);
    if (!f.read((char*)x.pc.data(),x.pc.size()*12)) throw runtime_error(argv[i]);
    if (!profile) validate(x,worker);
    scenes.push_back(std::move(x));
  }
  vector<size_t> order(scenes.size());
  iota(order.begin(),order.end(),0);
  if (profile) {
    uint64_t sum=0;
    worker.run(methods.front(),scenes.front().pc);
    counters("enable\n");
    for (int pass=0; pass<3; ++pass) {
      shuffle(order.begin(),order.end(),mt19937(42+pass));
      for (auto i : order) {
        auto out=worker.run(methods.front(),scenes[i].pc);
        sum+=out.size();
        if (!out.empty()) {
          uint32_t bits;
          memcpy(&bits,&out.back()[0],4);
          sum+=bits;
        }
      }
    }
    counters("disable\n");
    cout << sum << endl;
    return 0;
  }
  cout << "mode,pass,scene,variant,raw,filtered,us,correct,h0_error,output_bytes,touched_bytes,block_bytes,build_us,total_us\n";
  auto measure=[&](size_t i, const string &m, int pass) {
    auto &x=scenes[i];
    if (x.overflow && (m[0]=='H' || m=="D")) return;
    auto start=Clock::now();
    auto out=worker.run(m,x.pc);
    auto filtered=Clock::now();
#ifdef PIPELINE
    vamp::collision::MVT tree(out,.08f,lo,hi,.0025f);
    auto built=Clock::now();
#else
    auto built=filtered;
#endif
    double us=chrono::duration<double,micro>(filtered-start).count();
    check(x,m,out);
    cout << mode << ',' << pass << ',' << x.name << ',' << m << ',' << x.pc.size()
         << ',' << out.size() << ',' << us << ",1," << x.overflow << ',' << out.capacity()*12
         << ',' << (m=="F1"?worker.flat.touched.capacity()*4:m=="D"?worker.touched.capacity()*4:
                    m=="V"?worker.batch.storage.touched.capacity()*4:m=="B"?worker.blocks.touched.capacity()*8:0)
         << ',' << (m=="B"?worker.blocks.bytes:0)
         << ',' << chrono::duration<double,micro>(built-filtered).count()
         << ',' << chrono::duration<double,micro>(built-start).count() << '\n';
  };
  int n=methods.size();
  if (mode=="warm") {
    for (auto i : order)
      for (int j=-1; j<8; ++j)
        for (int k=0; k<n; ++k) measure(i,methods[(i+j+n+k)%n],j);
  } else if (mode=="change") {
    for (auto &m : methods) measure(0,m,-1);
    for (int j=0; j<max(4,n); ++j) {
      shuffle(order.begin(),order.end(),mt19937(42+j));
      for (int k=0; k<n; ++k)
        for (auto i : order) measure(i,methods[(j+k)%n],j);
    }
  } else return 1;
}
