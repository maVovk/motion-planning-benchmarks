#include "experiments.hh"
#include <chrono>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <set>
#include <sstream>
#include <sys/resource.h>
#include <vamp/collision/environment.hh>

namespace mutable_cloud
{
namespace vc = vamp::collision;
using Clock = std::chrono::steady_clock;

Index::Index(const Variant &method, const Parameters &parameters, const Frame &initial, bool measured)
  : variant(method), p(parameters), instrument(measured)
{
    build(initial);
}

Index::~Index() = default;

void Index::build(const Frame &target)
{
    xyz = &target.xyz;
    if (variant.method == Method::kd || variant.method == Method::kd_rebuild)
    {
        kd.reset();
        kd = std::make_unique<Tree>(target.points, p.point_radius, p.rmax, variant.settings, instrument, false);
    }
    else if (variant.method == Method::capt || variant.method == Method::capt_skip)
    {
        capt.reset();
        if (!xyz->empty())
            capt = std::make_unique<vc::CAPT>(*xyz, p.rmin, p.rmax, p.point_radius);
    }
    else
    {
        mvt.reset();
        if (!xyz->empty())
            mvt = std::make_unique<vc::MVT>(*xyz, p.rmax, p.lo, p.hi, p.point_radius);
    }
}

void Index::update(const Frame &target, const Delta &delta)
{
    if (variant.method == Method::kd)
        kd->apply(delta);
    else if ((variant.method != Method::capt_skip && variant.method != Method::mvt_skip) ||
             !delta.erase.empty() || !delta.insert.empty())
        build(target);
}

bool Index::collides(const Sphere &q)
{
    if (kd)
        return kd->collides(q);
    if (capt)
        return q.radius >= p.rmin && q.radius <= p.rmax ? capt->collides(q.center, q.radius)
                                                       : brute(*xyz, q, p.point_radius);
    if (mvt)
        return q.radius <= p.rmax ? mvt->collides(q.center, q.radius) : brute(*xyz, q, p.point_radius);
    return false;
}

Memory Index::memory() const
{
    if (kd)
        return kd->memory();
    Memory m;
    if (capt)
    {
        const auto size = [&](bool reserved) {
            const auto count = [reserved](const auto &v) { return reserved ? v.capacity() : v.size(); };
            return sizeof(vc::CAPT) + count(capt->tests) * sizeof(float) +
                count(capt->aff_starts) * sizeof(std::uint32_t) + count(capt->aabbs) * sizeof(vc::Volume) +
                (count(capt->affordances[0]) + count(capt->affordances[1]) + count(capt->affordances[2])) *
                    sizeof(vc::CAPT::FVectorT);
        };
        m.used = size(false);
        m.reserved = size(true);
        m.list_points = capt->affordances[0].size() * vamp::FloatVectorWidth;
        m.lists = (capt->affordances[0].capacity() + capt->affordances[1].capacity() +
                   capt->affordances[2].capacity()) * sizeof(vc::CAPT::FVectorT);
        m.depth = 1 + capt->nlog2;
    }
    if (mvt)
    {
        m.coordinates = sizeof(Point) * xyz->size();
        m.used = sizeof(vc::MVT) + mvt->point_coord_pool_used * sizeof(float) +
            mvt->hierarchy_pool_used_bytes + mvt->voxel_storage.size() * sizeof(vc::MVT::Voxel);
        m.reserved = sizeof(vc::MVT) + mvt->point_coord_pool_size * sizeof(float) +
            mvt->hierarchy_pool_size_bytes + mvt->voxel_storage.capacity() * sizeof(vc::MVT::Voxel);
    }
    return m;
}

std::vector<Variant> methods(bool eager)
{
    std::vector<Variant> result{
        {Method::capt, "CAPT"}, {Method::mvt, "MVT"}, {Method::kd, "A"},
        {Method::kd, "B-lazy-16", {32, .8, Policy::lazy}}};
    if (eager)
        result.push_back({Method::kd, "B-eager", {32, .8, Policy::eager}});
    return result;
}

namespace
{
struct QueryOrder
{
    std::string name;
    std::vector<std::size_t> before, after;
    std::size_t near = 0, hits = 0, unique = 0;
    std::uint64_t query_hash = 0, prior_hash = 0;
    void describe()
    {
        unique = std::set<std::size_t>(after.begin(), after.end()).size();
        query_hash = hash_bytes(after.data(), after.size() * sizeof(std::size_t));
        prior_hash = hash_bytes(before.data(), before.size() * sizeof(std::size_t));
    }
    double mean_radius = 0;
};
struct Measurement
{
    std::uint64_t initial = 0, prior = 0, update = 0, queries = 0, hash = 0, topology = 0;
    Memory memory;
    Counters counters;
    std::size_t prior_lists = 0;
};

std::uint64_t ns(Clock::time_point start)
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - start).count();
}

QueryOrder halton(const Series &series, std::size_t count, bool warm = true, bool extended = false)
{
    QueryOrder order;
    order.name = extended ? "halton-extended" : (warm ? "halton" : "halton-cold");
    require(!extended || count <= series.trace.spheres.size(), "Insufficient extended Halton spheres");
    for (std::size_t j = 0; j < count; ++j)
        order.after.push_back(extended ? j : j % series.trace.stock_spheres);
    if (warm)
        order.before = order.after;
    order.describe();
    return order;
}

void characterize(QueryOrder &order, const Series &series, std::size_t t)
{
    order.describe();
    double sum = 0;
    std::map<std::size_t, bool> results;
    for (auto id : order.after)
    {
        auto [it, fresh] = results.try_emplace(id);
        const auto &q = series.trace.spheres[id];
        if (fresh)
            it->second = brute(series.frames[t].xyz, q, series.p.point_radius);
        order.hits += it->second;
        sum += q.radius;
    }
    if (!order.after.empty())
        order.mean_radius = sum / order.after.size();
}

std::vector<QueryOrder> locality(const Series &series, std::size_t t, std::size_t wanted)
{
    const auto &tr = series.transitions.at({0, t});
    const auto R = series.p.rmax + series.p.point_radius;
    std::vector<std::size_t> near, far;
    for (std::size_t i = 0; i < series.trace.spheres.size(); ++i)
    {
        const auto &q = series.trace.spheres[i];
        float best = std::numeric_limits<float>::infinity();
        for (const auto *points : {&tr.delta.erase, &tr.delta.insert})
            for (const auto &p : *points)
                best = std::min(best, distance2(q.center, p.xyz));
        if (best <= squared(R))
            near.push_back(i);
        else if (best > squared(2 * R))
            far.push_back(i);
    }
    // Pair query strata when both distance bands can supply enough spheres.
    using Key = std::pair<float, bool>;
    const auto groups = [&](const std::vector<std::size_t> &ids) {
        std::map<Key, std::vector<std::size_t>> buckets;
        for (auto id : ids)
        {
            const auto &q = series.trace.spheres[id];
            buckets[{q.radius, brute(series.frames[t].xyz, q, series.p.point_radius)}].push_back(id);
        }
        return buckets;
    };
    if (near.size() >= wanted && far.size() >= wanted)
    {
        auto near_groups = groups(near);
        const auto far_groups = groups(far);
        std::vector<std::pair<std::size_t, std::size_t>> paired;
        for (const auto &[key, ids] : near_groups)
        {
            const auto it = far_groups.find(key);
            if (it != far_groups.end())
                for (std::size_t j = 0; j < std::min(ids.size(), it->second.size()); ++j)
                    paired.emplace_back(ids[j], it->second[j]);
        }
        if (paired.size() >= wanted)
        {
            std::sort(paired.begin(), paired.end());
            near.clear();
            far.clear();
            for (const auto &[a, b] : paired)
            {
                near.push_back(a);
                far.push_back(b);
            }
        }
    }
    const auto count = std::min({wanted, near.size(), far.size()}) / 4 * 4;
    if (!count)
        return {};
    std::vector<QueryOrder> orders;
    for (unsigned percent : {0, 25, 50, 75, 100})
    {
        QueryOrder order;
        order.name = "near-" + std::to_string(percent);
        order.near = percent * count / 100;
        for (std::size_t j = 0; j < count; ++j)
            order.after.push_back(j % 4 < percent / 25 ? near[j] : far[j]);
        std::sort(order.after.begin(), order.after.end());
        order.before = order.after;
        characterize(order, series, t);
        orders.push_back(std::move(order));
    }
    auto shift = orders.back();
    shift.name = "far-to-near";
    shift.before = orders.front().after;
    shift.describe();
    orders.push_back(std::move(shift));
    auto original = halton(series, count);
    for (auto id : original.after)
    {
        const auto &center = series.trace.spheres[id].center;
        const auto close = [&](const Cloud &points) {
            return std::any_of(points.begin(), points.end(), [&](const Record &p) {
                return distance2(center, p.xyz) <= squared(R);
            });
        };
        original.near += close(tr.delta.erase) || close(tr.delta.insert);
    }
    characterize(original, series, t);
    orders.push_back(std::move(original));
    return orders;
}

void checked_answers(const fs::path &data, const Series &series, std::size_t s, std::size_t t,
                     const QueryOrder &order, const Variant &variant, const std::vector<unsigned char> &a,
                     const std::vector<unsigned char> &expected)
{
    if (a == expected)
        return;
    for (std::size_t i = 0; i < a.size(); ++i)
        if (a[i] != expected[i])
        {
            const auto id = order.after[i];
            const auto oracle = brute(series.frames[t].xyz, series.trace.spheres[id], series.p.point_radius);
            save_failure(data, series, s, t, id, variant.name, oracle, a[i]);
            throw std::runtime_error("Answer checksum mismatch in " + variant.name);
        }
}

class Runner
{
public:
    Runner(fs::path data_path, const fs::path &destination, ExperimentOptions options_in)
      : data(std::move(data_path)), out(destination), options(std::move(options_in)),
        sha(read_json(data / "viewer_manifest.json")["sha"].asString()),
        results(output(out / "results.csv")), lists(output(out / "list_events.csv")),
        repeats(options.smoke ? 3 : 15), warmups(options.smoke ? 1 : 3)
    {
        results << "sha,experiment,scene,robot,mode,condition,seed,s,t,method,B,balance,K,budget,split,policy,eager_limit,Q,"
                   "order,unique_q,near_q,collision_q,mean_radius,repeat,step,cycle,order_slot,ns,nt,deleted,inserted,delta_fraction,"
                   "raw_changes,raw_fraction,touched_voxels,initial_ns,prior_ns,index_ns,queries_ns,frame_ns,ns_per_sphere,"
                   "answer_hash,query_hash,prior_query_hash,topology,used_bytes,reserved_bytes,coordinate_bytes,id_bytes,node_bytes,list_bytes,list_points,"
                   "depth,leaves,free_nodes,free_blocks,leaf_capacity,list_cells,prior_lists,duplication,routes,touched_leaves,scanned,splits,merges,"
                   "rebuilds,root_rebuilds,rebuilt_points,median_fallbacks,nodes,blocks,hits,misses,invalidated_queries,"
                   "built,candidates,invalidated,evicted,aborted,retired_hits,candidate_blocks,temporary_bytes,build_list_ns,"
                   "drop_ns,status\n" << std::setprecision(12);
        lists << "experiment,robot,mode,condition,seed,s,t,method,Q,order,step,cycle,event,candidates,hits,build_ns\n";
    }

    void suite(const Series &s);
    void adaptive(const Series &s, Settings profile, std::size_t best_k);
    std::size_t measured_rows = 0;

private:
    fs::path data, out;
    ExperimentOptions options;
    std::string sha;
    std::ofstream results, lists;
    int repeats, warmups;
    std::map<std::string, std::size_t> timing_counts;

    bool selected(const std::string &experiment) const
    {
        return options.series == "all" || options.series == experiment;
    }

    void row(const std::string &experiment, const Series &s, std::size_t source, std::size_t target,
             const Transition &tr, const Variant &method, const QueryOrder &order, int repeat,
             std::size_t step, std::size_t cycle, std::size_t slot, const Measurement &m,
             const std::string &status = "ok");
    void independent(const std::string &experiment, const Series &s, std::size_t t, const QueryOrder &order,
                     std::vector<Variant> variants);
    void continuous(const Series &s, std::vector<Variant> variants);
    bool run_method(const Variant &m) const { return options.method.empty() || m.name == options.method; }
    Measurement measure(Index &index, const Series &s, std::size_t target, const Transition &tr,
                        const QueryOrder &order, std::vector<unsigned char> &answers, bool diagnostic);
    void list_rows(const std::string &experiment, const Series &s, std::size_t source, std::size_t target,
                   const Variant &method, const QueryOrder &order, std::size_t step, std::size_t cycle, Index &index);
};

void Runner::row(const std::string &experiment, const Series &s, std::size_t source, std::size_t target,
                 const Transition &tr, const Variant &method, const QueryOrder &order, int repeat,
                 std::size_t step, std::size_t cycle, std::size_t slot, const Measurement &m, const std::string &status)
{
    const auto &config = method.settings;
    const auto ns_points = s.frames[source].points.size(), nt_points = s.frames[target].points.size();
    const auto total = m.update + m.queries;
    const auto q = order.after.size();
    results << sha << ',' << experiment << ',' << s.scene << ',' << s.robot << ',' << s.mode << ','
            << s.condition << ',' << s.seed << ',' << source << ',' << target << ',' << method.name << ','
            << config.block << ',' << config.balance << ',' << config.threshold << ',' << config.budget << ','
            << int(config.split) << ',' << int(config.policy) << ',' << config.eager_limit << ',' << q << ',' << order.name
            << ',' << order.unique << ',' << order.near
            << ',' << order.hits << ',' << order.mean_radius << ',' << repeat << ',' << step << ',' << cycle << ','
            << slot << ',' << ns_points << ',' << nt_points << ',' << tr.delta.erase.size()
            << ',' << tr.delta.insert.size() << ',' << tr.fraction(s.frames[source], s.frames[target]) << ','
            << tr.raw_changes << ',' << (tr.raw_size ? double(tr.raw_changes) / tr.raw_size : 0.) << ',' << tr.touched
            << ',' << m.initial << ',' << m.prior << ',' << m.update << ',' << m.queries << ',' << total << ',';
    if (q)
        results << double(total) / q;
    else
        results << "NA";
    const auto &mem = m.memory;
    const auto &c = m.counters;
    results << ',' << m.hash << ',' << order.query_hash << ',' << order.prior_hash << ',' << m.topology
            << ',' << mem.used << ',' << mem.reserved << ',' << mem.coordinates
            << ',' << mem.ids << ',' << mem.nodes << ',' << mem.lists << ',' << mem.list_points << ',' << mem.depth
            << ',' << mem.leaves << ',' << mem.free_nodes << ',' << mem.free_blocks << ',' << mem.leaf_capacity << ','
            << mem.list_cells << ',' << m.prior_lists << ',' << (nt_points ? double(mem.list_points) / nt_points : 0.) << ',' << c.routes << ','
            << c.touched << ',' << c.scanned << ',' << c.splits << ',' << c.merges << ',' << c.rebuilds << ','
            << c.root_rebuilds << ',' << c.rebuilt_points << ',' << c.median_fallbacks << ',' << c.nodes << ','
            << c.blocks << ',' << c.hits << ',' << c.misses << ',' << c.invalidated_queries << ',' << c.built << ','
            << c.candidates << ',' << c.invalidated << ',' << c.evicted << ',' << c.aborted << ',' << c.retired_hits
            << ',' << c.candidate_blocks << ',' << c.temporary_bytes << ',' << c.build_ns << ',' << c.drop_ns << ','
            << status << '\n';
    measured_rows += repeat >= 0 && status == "ok";
}

void Runner::list_rows(const std::string &experiment, const Series &s, std::size_t source, std::size_t target,
                       const Variant &method, const QueryOrder &order, std::size_t step, std::size_t cycle, Index &index)
{
    if (auto *tree = index.tree())
    {
        for (const auto &event : tree->list_events)
        {
            lists << experiment << ',' << s.robot << ',' << s.mode << ',' << s.condition << ',' << s.seed
                  << ',' << source << ',' << target << ',' << method.name << ',' << order.after.size() << ','
                  << order.name << ',' << step << ',' << cycle;
            for (auto value : event)
                lists << ',' << value;
            lists << '\n';
        }
        tree->list_events.clear();
    }
}

Measurement Runner::measure(Index &index, const Series &s, std::size_t target, const Transition &tr,
                            const QueryOrder &order, std::vector<unsigned char> &answers, bool diagnostic)
{
    const auto &trace = s.trace.spheres;
    answers.resize(order.after.size());
    if (diagnostic && index.tree())
    {
        index.tree()->counters = {};
        index.tree()->list_events.clear();
    }
    Measurement m;
    if (diagnostic && index.tree())
        m.prior_lists = index.memory().list_cells;
    auto start = Clock::now();
    index.update(s.frames[target], tr.delta);
    m.update = ns(start);
    if (!order.after.empty())
    {
        start = Clock::now();
        for (std::size_t j = 0; j < order.after.size(); ++j)
            answers[j] = index.collides(trace[order.after[j]]);
        m.queries = ns(start);
    }
    m.hash = hash_bytes(answers.data(), answers.size());
    if (diagnostic)
    {
        m.memory = index.memory();
        if (auto *tree = index.tree())
        {
            m.counters = tree->counters;
            m.topology = tree->topology();
        }
    }
    return m;
}

void Runner::independent(const std::string &experiment, const Series &s, std::size_t t,
                         const QueryOrder &order, std::vector<Variant> variants)
{
    const auto &tr = s.transitions.at({0, t});
    variants.erase(std::remove_if(variants.begin(), variants.end(), [&](const Variant &v) {
        return !run_method(v);
    }), variants.end());
    if (variants.empty())
        return;
    std::vector<unsigned char> expected, answers;
    if (options.isolated_rss)
    {
        Index index(variants.front(), s.p, s.frames[0]);
        for (auto id : order.before)
            index.collides(s.trace.spheres[id]);
        measure(index, s, t, tr, order, answers, false);
        rusage usage{};
        require(getrusage(RUSAGE_SELF, &usage) == 0, "Could not read peak RSS");
        auto rss = output(out / "peak_rss.csv");
        rss << "sha,robot,mode,method,s,t,Q,peak_rss_bytes,answer_hash\n"
            << sha << ',' << s.robot << ',' << s.mode << ',' << variants.front().name << ",0," << t << ','
            << order.after.size() << ','
#ifdef __APPLE__
            << usage.ru_maxrss
#else
            << usage.ru_maxrss * 1024
#endif
            << ',' << hash_bytes(answers.data(), answers.size()) << '\n';
        ++measured_rows;
        return;
    }
    bool reference = false;
    std::map<std::string, bool> unavailable;
    std::vector<std::vector<std::uint64_t>> times(variants.size());
    auto execute = [&](int repeat, bool diagnostic) {
        std::uint64_t topology = 0;
        for (std::size_t slot = 0; slot < variants.size(); ++slot)
        {
            const auto at = (slot + std::size_t(repeat + warmups + 1)) % variants.size();
            const auto &variant = variants[at];
            if (unavailable[variant.name])
                continue;
            try
            {
                auto start = Clock::now();
                Index index(variant, s.p, s.frames[0], diagnostic);
                const auto initial = ns(start);
                if (diagnostic && index.tree())
                {
                    index.tree()->record_list_events = experiment == "E0";
                    index.tree()->record_invalidated_cells = experiment == "E3";
                }
                start = Clock::now();
                std::size_t prior_hits = 0;
                for (auto id : order.before)
                    prior_hits += index.collides(s.trace.spheres[id]);
                const auto prior = order.before.empty() ? 0 : ns(start);
                require(prior_hits <= order.before.size(), "Invalid prior answer count");
                if (diagnostic && experiment == "E0")
                    list_rows(experiment, s, 0, t, variant, order, 0, 0, index);
                auto m = measure(index, s, t, tr, order, answers, diagnostic);
                m.initial = initial;
                m.prior = prior;
                if (!reference)
                {
                    expected = answers;
                    reference = true;
                }
                else
                    checked_answers(data, s, 0, t, order, variant, answers, expected);
                if (diagnostic && index.tree() && variant.method == Method::kd &&
                    variant.settings.block == 32 && variant.settings.balance == .8 &&
                    variant.settings.split == SplitRule::exact)
                {
                    require(!topology || topology == m.topology, "A and B diverged in topology");
                    topology = m.topology;
                }
                if (repeat >= 0)
                    times[at].push_back(m.update + m.queries);
                if (repeat >= 0 || diagnostic)
                    row(experiment, s, 0, t, tr, variant, order, repeat, 0, 0, slot, m);
                if (diagnostic)
                    list_rows(experiment, s, 0, t, variant, order, 1, 0, index);
            }
            catch (const Tree::EagerLimit &)
            {
                unavailable[variant.name] = true;
                row(experiment, s, 0, t, tr, variant, order, -1, 0, 0, slot, {}, "eager-memory-limit");
            }
        }
    };
    int limit = repeats;
    for (int repeat = -warmups; repeat < limit; ++repeat)
    {
        execute(repeat, false);
        if (!options.smoke && repeat + 1 == repeats)
        {
            for (auto observations : times)
            {
                if (observations.size() < static_cast<std::size_t>(repeats))
                    continue;
                std::sort(observations.begin(), observations.end());
                if (observations[11] > 1.25 * observations[3])
                    limit = 30;
            }
        }
    }
    timing_counts[experiment] += limit;
    execute(-1, true);
}

void Runner::continuous(const Series &s, std::vector<Variant> variants)
{
    auto order = halton(s, options.smoke ? 256 : 4096, false);
    order.name = "halton-continuous";
    const auto cycles = options.smoke ? 2 : 25;
    const auto last = s.frames.size() - 1;
    const bool rigid = s.condition == "labelled-rigid-100";
    const auto steps = rigid ? last : 2 * cycles * last;
    std::vector<std::uint64_t> hashes(steps), topologies(steps);
    for (bool diagnostic : {false, true})
        for (std::size_t slot = 0; slot < variants.size(); ++slot)
        {
            const auto &variant = variants[slot];
            if (!run_method(variant))
                continue;
            try
            {
                auto start = Clock::now();
                Index index(variant, s.p, s.frames[0], diagnostic);
                const auto initial = ns(start);
                std::vector<unsigned char> answers;
                std::size_t source = 0;
                for (std::size_t step = 0; step < steps; ++step)
                {
                    const auto phase = step % (2 * last) + 1;
                    const auto target = phase <= last ? phase : 2 * last - phase;
                    const auto key = std::minmax(source, target);
                    const auto &tr = s.transitions.at(key);
                    Transition inverse;
                    const Transition *edit = &tr;
                    if (target < source)
                    {
                        inverse = tr;
                        std::swap(inverse.delta.erase, inverse.delta.insert);
                        std::swap(inverse.gained, inverse.lost);
                        edit = &inverse;
                    }
                    auto m = measure(index, s, target, *edit, order, answers, diagnostic);
                    m.initial = step == 0 ? initial : 0;
                    if (!hashes[step])
                        hashes[step] = m.hash;
                    else if (m.hash != hashes[step])
                    {
                        std::vector<unsigned char> expected;
                        for (auto id : order.after)
                            expected.push_back(brute(s.frames[target].xyz, s.trace.spheres[id], s.p.point_radius));
                        checked_answers(data, s, source, target, order, variant, answers, expected);
                        throw std::runtime_error("A different E2 method supplied the incorrect answer");
                    }
                    if (diagnostic && index.tree())
                    {
                        if (!topologies[step])
                            topologies[step] = m.topology;
                        require(topologies[step] == m.topology, "A and B diverged during continuous replay");
                    }
                    row("E2", s, source, target, *edit, variant, order, diagnostic ? -1 : 0, step + 1,
                        step / (2 * last), slot, m);
                    if (diagnostic)
                        list_rows("E2", s, source, target, variant, order, step + 1, step / (2 * last), index);
                    source = target;
                }
            }
            catch (const Tree::EagerLimit &)
            {
                row("E2", s, 0, 0, s.transitions.at({0, 0}), variant, order, -1, 0, 0, slot, {}, "eager-memory-limit");
            }
        }
}

void Runner::suite(const Series &s)
{
    const bool stock = s.condition == "stock";
    const auto last = s.frames.size() - 1;
    const auto base = methods();
    if (options.isolated_rss)
    {
        if (stock)
            independent("E1", s, 10, halton(s, 4096), base);
        return;
    }
    if (stock && selected("E0") && s.robot == "ur5")
    {
        auto variants = base;
        variants.push_back({Method::kd, "B-miss", {32, .8, Policy::miss}});
        for (std::size_t t : {0, 1, 10, 20})
            independent("E0", s, t, halton(s, options.smoke ? 1024 : 4096), variants);
    }
    if ((stock || s.condition == "fine") && selected("E1"))
    {
        const std::vector<std::size_t> sizes = options.smoke ? std::vector<std::size_t>{0, 4096}
                                                              : std::vector<std::size_t>{0, 256, 4096, 65536};
        for (std::size_t t = 0; t <= last; ++t)
        {
            if (options.smoke && t != 0 && t != 1 && t != last / 2 && t != last)
                continue;
            for (auto q : sizes)
                independent("E1", s, t, halton(s, q), base);
            if (stock && (t == 0 || t == 1 || t == 10 || t == last))
            {
                auto controls = base;
                controls.push_back({Method::kd_rebuild, "A-rebuild"});
                if (t == 0)
                {
                    controls.push_back({Method::capt_skip, "CAPT-skip-empty"});
                    controls.push_back({Method::mvt_skip, "MVT-skip-empty"});
                }
                independent("E1", s, t, halton(s, 4096, false), controls);
                if (!options.smoke)
                    independent("E1", s, t, halton(s, 65536, true, true), base);
            }
        }
    }
    if ((stock || s.condition == "labelled-rigid-100") && selected("E2"))
        continuous(s, base);
    if (stock && selected("E3"))
    {
        const auto t = std::size_t(10);
        const auto orders = locality(s, t, options.smoke ? 512 : 4096);
        if (orders.empty())
        {
            auto missing = halton(s, 0);
            missing.name = "near-far-unavailable";
            for (const auto &v : base)
                row("E3", s, 0, t, s.transitions.at({0, t}), v, missing, -1, 0, 0, 0, {}, "insufficient-distance-groups");
        }
        for (const auto &order : orders)
            independent("E3", s, t, order, base);
    }
    if (selected("E4") && s.condition != "fine" && s.condition != "labelled-rigid-100")
    {
        std::vector<std::pair<double, std::size_t>> deltas;
        for (std::size_t t = 1; t <= last; ++t)
            deltas.emplace_back(s.transitions.at({0, t}).fraction(s.frames[0], s.frames[t]), t);
        std::sort(deltas.begin(), deltas.end());
        std::vector<Variant> variants{{Method::kd, "A"}, {Method::kd, "A-B16", {16}},
                                      {Method::kd, "A-B64", {64}}, {Method::kd, "A-B128", {128}},
                                      {Method::kd, "A-balance70", {32, .7}}, {Method::kd, "A-balance90", {32, .9}}};
        auto settings = Settings{};
        settings.split = SplitRule::sample;
        variants.push_back({Method::kd, "A-sample63", settings});
        settings.split = SplitRule::geometry;
        variants.push_back({Method::kd, "A-geometry", settings});
        settings = {32, .8, Policy::lazy};
        for (std::size_t threshold : {1, 4, 16, 64})
        {
            settings.threshold = threshold;
            variants.push_back({Method::kd, "B-lazy-" + std::to_string(threshold), settings});
        }
        settings.threshold = 16;
        settings.budget = .25;
        variants.push_back({Method::kd, "B-budget-quarter", settings});
        settings.budget = 4;
        variants.push_back({Method::kd, "B-budget-four", settings});
        variants.push_back(base.back());
        std::set<std::size_t> indices{0, deltas.size() / 2, deltas.size() - 1};
        if (options.smoke)
            indices = {deltas.size() / 2};
        for (auto position : indices)
            independent("E4", s, deltas[position].second, halton(s, options.smoke ? 1024 : 4096), variants);
    }
}
void Runner::adaptive(const Series &s, Settings profile, std::size_t best_k)
{
    if (s.robot != "fetch" || s.condition != "stock")
        return;
    Settings fixed{32, .8, Policy::lazy, best_k};
    const std::vector<Variant> variants{
        {Method::kd, "A"}, {Method::kd, "B-lazy-" + std::to_string(best_k), fixed},
        {Method::kd, "B-adaptive", profile}};
    // Use preceding queries and repeated changes so local interval history is available.
    continuous(s, variants);
    for (std::size_t t : {1, 10, 20})
        independent("E4-adaptive", s, t, halton(s, 4096), variants);
}

}

void run_experiments(const fs::path &data, const fs::path &out, const ExperimentOptions &options)
{
    require(std::set<std::string>{"E0", "E1", "E2", "E3", "E4", "all"}.count(options.series), "Unknown experiment");
    auto workloads = read_workload(data, options.selection);
    fs::create_directories(out);
    Json::Value metadata;
    const auto exported = read_json(data / "viewer_manifest.json");
    metadata["sha"] = exported["sha"];
    metadata["source_manifest"] = exported["source_manifest"];
    metadata["workload"] = fs::absolute(data).string();
    metadata["experiment"] = options.series;
    metadata["selection"] = options.selection;
    metadata["method"] = options.method;
    metadata["smoke"] = options.smoke;
    metadata["compiler"] = __VERSION__;
    metadata["simd_lanes"] = Json::UInt64(vamp::FloatVectorWidth);
    metadata["thread_count"] = 1;
    metadata["clock"] = "std::chrono::steady_clock";
    metadata["warmups"] = options.smoke ? 1 : 3;
    metadata["paired_repeats"] = options.smoke ? 3 : 15;
    metadata["increase_repeats"] = "Increase to 30 when any method's frame-time Q3 exceeds 1.25 times Q1";
    metadata["bootstrap_seed"] = 6174;
    metadata["settings"] = exported["config"];
    write_json(out / "run.json", metadata);

    Runner runner(data, out, options);
    for (const auto &series : workloads)
    {
        std::cout << options.series << ' ' << series.robot << ' ' << series.mode << ' ' << series.condition << '\n'
                  << std::flush;
        runner.suite(series);
    }
    require(runner.measured_rows, "No usable measurement rows for this selection");
    std::cout << runner.measured_rows << " timing rows\n";
}

void run_adaptive(const fs::path &data, const fs::path &fixed, const fs::path &out)
{
    const auto best_k = best_fixed_k(fixed);
    const auto workloads = read_workload(data, "stock");
    std::array<PilotGroup, 6> groups;
    for (const auto &series : workloads)
    {
        if (series.robot == "fetch")
            continue;
        const Variant eager{Method::kd, "B-eager", {32, .8, Policy::eager}};
        Index pilot(eager, series.p, series.frames[0]);
        pilot.tree()->calibration = &groups;
        for (std::size_t t = 1; t < series.frames.size(); ++t)
        {
            pilot.update(series.frames[t], series.transitions.at({t - 1, t}).delta);
            for (std::size_t j = 0; j < 4096; ++j)
                pilot.tree()->profile_query(series.trace.spheres[(t - 1) * 4096 + j], groups);
        }
    }
    Settings profile{32, .8, Policy::adaptive};
    Json::Value metadata;
    metadata["fixed_k"] = Json::UInt64(best_k);
    metadata["training"] = "UR5 and Panda stock sequences, 4096 chronological extended Halton spheres per frame";
    metadata["holdout"] = "Fetch, both stock modes";
    metadata["groups"] = Json::arrayValue;
    for (std::size_t j = 0; j < groups.size(); ++j)
    {
        const auto &group = groups[j];
        const double gain = group.samples ? (double(group.ordinary_ns) - group.hit_ns) / group.samples : 0.;
        const double build = group.builds ? double(group.build_ns) / group.builds : 0.;
        const double drop = group.retired ? double(group.drop_ns) / group.retired : 0.;
        if (group.samples >= 64 && group.builds)
            profile.minimum_hits[j] = gain > 0 ? static_cast<int>(std::min(10000000., std::ceil((build + drop) / gain))) : 0;
        Json::Value row;
        row["occupancy"] = j < 3 ? "<=B/2" : ">B/2";
        row["candidates"] = j % 3 == 0 ? "<=2B" : j % 3 == 1 ? "(2B,8B]" : ">8B";
        row["paired_queries"] = Json::UInt64(group.samples);
        row["lists_built"] = Json::UInt64(group.builds);
        row["lists_retired"] = Json::UInt64(group.retired);
        row["estimated_gain_ns"] = gain;
        row["estimated_build_ns"] = build;
        row["estimated_drop_ns"] = drop;
        row["minimum_future_hits"] = profile.minimum_hits[j];
        metadata["groups"].append(row);
    }
    fs::create_directories(out);
    write_json(out / "adaptive_profile.json", metadata);
    Runner runner(data, out, {"E4", "fetch", ""});
    for (const auto &series : workloads)
        runner.adaptive(series, profile, best_k);
    require(runner.measured_rows, "No holdout timing rows");
}

}
