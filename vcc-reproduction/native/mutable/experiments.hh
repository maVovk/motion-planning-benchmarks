#pragma once

#include "tree.hh"
#include "workload.hh"
#include <memory>

namespace vamp::collision { struct CAPT; struct MVT; }
namespace mutable_cloud
{
enum class Method { capt, mvt, kd, kd_rebuild, capt_skip, mvt_skip };
struct Variant
{
    Method method;
    std::string name;
    Settings settings{};
};

class Index
{
public:
    Index(const Variant &variant, const Parameters &parameters, const Frame &initial,
          bool instrument = false);
    ~Index();
    void update(const Frame &target, const Delta &delta);
    bool collides(const Sphere &query);
    Memory memory() const;
    Tree *tree() { return kd.get(); }

private:
    void build(const Frame &target);
    Variant variant;
    Parameters p;
    bool instrument;
    std::unique_ptr<Tree> kd;
    std::unique_ptr<vamp::collision::CAPT> capt;
    std::unique_ptr<vamp::collision::MVT> mvt;
    const Points *xyz = nullptr;
};

struct ExperimentOptions
{
    std::string series, selection, method;
    bool smoke = false;
    bool isolated_rss = false;
};
std::vector<Variant> methods(bool eager = true);
void run_experiments(const fs::path &data, const fs::path &out, const ExperimentOptions &options);
void aggregate(const fs::path &out);
std::size_t best_fixed_k(const fs::path &fixed);
void run_adaptive(const fs::path &data, const fs::path &fixed, const fs::path &out);
void check_small();
void check_workload(const fs::path &path, const std::string &selection);
}
