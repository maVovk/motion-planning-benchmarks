#include "experiments.hh"
#include <iostream>
#include <random>

namespace mutable_cloud
{
namespace
{
Points coordinates(const Cloud &cloud)
{
    Points xyz;
    for (const auto &p : cloud)
        xyz.push_back(p.xyz);
    return xyz;
}

void oracle(Tree &tree, const Cloud &cloud, const std::vector<Sphere> &spheres, float pr)
{
    const auto xyz = coordinates(cloud);
    for (const auto &sphere : spheres)
        require(tree.collides(sphere) == brute(xyz, sphere, pr), "Small-cloud sphere mismatch");
    tree.verify(cloud);
}

void boundary_tests(Settings settings)
{
    constexpr auto pr = .03125f;
    const auto tangent = .125f + pr;
    Cloud cloud;
    Tree tree(cloud, pr, .5f, settings, true);
    std::vector<Sphere> spheres{
        {{0, 0, 0}, 0}, {{0, 0, 0}, pr},
        {{tangent, 0, 0}, .125f}, {{std::nextafter(tangent, 0.f), 0, 0}, .125f},
        {{std::nextafter(tangent, 1.f), 0, 0}, .125f}, {{1, 0, 0}, 1},
        {{-.5f, 0, 0}, .5f}, {{100, 0, 0}, .5f}};
    oracle(tree, cloud, spheres, pr);
    cloud.push_back({{0, 0, 0}, 0});
    tree.apply({{}, cloud});
    for (int i = 0; i < 5; ++i)
        oracle(tree, cloud, spheres, pr);
    tree.apply({});
    oracle(tree, cloud, spheres, pr);
    const Delta invalid[] = {
        {{{{0, 0, 0}, 200}}, {}},
        {{cloud[0], cloud[0]}, {}},
        {{{{.1f, 0, 0}, 0}}, {}},
        {{}, cloud}
    };
    for (const auto &d : invalid)
    {
        bool threw = false;
        try { tree.apply(d); }
        catch (const std::runtime_error &) { threw = true; }
        require(threw, "Invalid update accepted");
        tree.verify(cloud);
    }
    Cloud repeated;
    for (Id i = 1; i < 200; ++i)
        repeated.push_back({cloud[0].xyz, i});
    tree.apply({{}, repeated});
    cloud.insert(cloud.end(), repeated.begin(), repeated.end());
    oracle(tree, cloud, spheres, pr);
    tree.apply({cloud, {}});
    oracle(tree, {}, spheres, pr);
    tree.apply({{}, repeated});
    tree.set_max_radius(.25f);
    oracle(tree, repeated, spheres, pr);
}

void invalidation_tests()
{
    const Settings config{2, .8, Policy::lazy, 1, 4};
    Cloud slab{{{-3, 0, 0}, 0}, {{-2, 0, 0}, 1}, {{.5f, 0, 0}, 2},
               {{-1.f, 0, 0}, 3}, {{4, 0, 0}, 4}, {{5, 0, 0}, 5}};
    Tree tree(slab, 0, .25f, config, true);
    // Keep the 0.5 split while moving its original point outside edge's radius.
    const auto old = slab[2];
    slab[2].xyz[0] = .75f;
    tree.apply({{old}, {slab[2]}});
    const Sphere edge{{.4f, 0, 0}, .125f}, distant{{4, 0, 0}, .125f};
    const std::vector<Sphere> queries{edge, distant, {{.5f, 0, 0}, .125f}, {{.49f, .8f, 0}, .25f}};
    oracle(tree, slab, queries, 0);
    oracle(tree, slab, queries, 0);
    require(tree.counters.hits && tree.counters.built && !tree.collides(edge), "Cache did not warm");
    const auto before = tree.counters.invalidated;
    Record insertion{{.51f, 0, 0}, 100};
    tree.apply({{}, {insertion}});
    slab.push_back(insertion);
    require(tree.counters.invalidated > before, "Cross-split insertion did not invalidate lists");
    const auto hits = tree.counters.hits;
    require(tree.collides(distant) && tree.counters.hits == hits + 1, "Far cache did not survive update");
    require(tree.collides(edge), "Cross-cell insertion missed");
    oracle(tree, slab, queries, 0);
    tree.apply({{insertion}, {}});
    slab.pop_back();
    require(!tree.collides(edge), "Cross-cell deletion left a stale collision");
    oracle(tree, slab, queries, 0);

    Tree empty({}, 0, .25f, {2, .8, Policy::eager}, true);
    require(empty.memory().list_cells == 1 && empty.memory().list_points == 0,
            "An eager empty root should have a valid empty list");
    empty.apply({{}, {insertion}});
    require(empty.counters.invalidated == 1 && empty.collides({insertion.xyz, .125f}),
            "Inserting into a valid empty cell did not invalidate its list");

    Tree tiny(slab, 0, .25f, {2, .8, Policy::lazy, 1, .10}, true);
    for (int i = 0; i < 3; ++i)
        oracle(tiny, slab, queries, 0);
    require(tiny.counters.aborted || tiny.counters.evicted, "Cache budget was not exercised");
    // Expand this fixture into many cells so the budget allows a list and forces LRU.
    Cloud line;
    for (Id id = 0; id < 64; ++id)
        line.push_back({{float(id) * 2.f, 0, 0}, id});
    Settings lru_config{2, .8, Policy::lazy, 1, .08};
    Tree bounded(line, 0, .25f, lru_config, true);
    std::vector<Sphere> on_line;
    for (const auto &p : line)
        on_line.push_back({p.xyz, .125f});
    oracle(bounded, line, on_line, 0);
    require(bounded.counters.evicted, "LRU eviction was not exercised");
    const auto built = bounded.counters.built;
    oracle(bounded, line, on_line, 0);
    require(bounded.counters.built == built, "Evicted entry rebuilt in the same frame");
    bounded.apply({});
    oracle(bounded, line, on_line, 0);
    require(bounded.counters.built > built, "Eviction block did not reset next frame");
}

void random_test(Settings config, unsigned seed)
{
    std::mt19937 rng(seed);
    auto random = [&] { return (int(rng() % 33) - 16) / 8.f; };
    Cloud cloud;
    Tree tree(cloud, .03125f, .5f, config, true);
    Id next_id = 0;
    for (int frame = 0; frame < 110; ++frame)
    {
        Delta edits;
        if (frame == 80)
        {
            edits.erase = cloud;
            cloud.clear();
        }
        else if (frame < 55)
        {
            // Ordered inserts force root rebalancing and repeated splits.
            edits.insert.push_back({{float(frame) * .125f, 0, 0}, next_id++});
        }
        else
        {
            for (std::size_t j = rng() % 7; j && !cloud.empty(); --j)
            {
                const auto ix = rng() % cloud.size();
                edits.erase.push_back(cloud[ix]);
                cloud.erase(cloud.begin() + ix);
            }
            for (std::size_t j = rng() % 6; j; --j)
                edits.insert.push_back({{random(), random(), frame % 2 ? random() : 0.f}, next_id++});
        }
        cloud.insert(cloud.end(), edits.insert.begin(), edits.insert.end());
        tree.apply(edits);
        std::vector<Sphere> queries;
        for (int j = 0; j < 80; ++j)
            queries.push_back({{random(), random(), random()}, (rng() % 6) / 8.f});
        for (const auto &p : cloud)
            queries.push_back({p.xyz, .125f});
        for (int i = 0; i < 3; ++i)
            oracle(tree, cloud, queries, .03125f);
    }
    require(tree.counters.splits && tree.counters.root_rebuilds, "Tree maintenance was not exercised");
}

void adapter_tests()
{
    const Parameters p{{0, 0, 0}, {-2, -2, -2}, {2, 2, 2}, 2, .031f, .03125f, .125f, .5f};
    const Frame empty;
    const Frame one{{{0, 0, 0}}, {{{0, 0, 0}, 0}}};
    const float tangent = .125f + p.point_radius;
    for (auto method : methods())
    {
        Index index(method, p, empty);
        require(!index.collides({{0, 0, 0}, .125f}), "Empty adapter reported a collision");
        index.update(one, {{}, one.points});
        for (auto x : {tangent, std::nextafter(tangent, 0.f), std::nextafter(tangent, 1.f), -3.f, 3.f})
        {
            const Sphere query{{x, 0, 0}, .125f};
            require(index.collides(query) == brute(one.xyz, query, p.point_radius),
                    "Adapter tangency mismatch in " + method.name);
        }
        index.update(empty, {one.points, {}});
        require(!index.collides({{0, 0, 0}, p.rmax}), "Adapter retained deleted point");
    }
}
}

void check_small()
{
    adapter_tests();
    for (auto policy : {Policy::off, Policy::eager, Policy::lazy, Policy::adaptive})
    {
        Settings config{4, .8, policy, 1, 1};
        if (policy == Policy::adaptive)
            config.minimum_hits = {3, 5, 0, 2, 4, 0};
        boundary_tests(config);
        for (unsigned seed : {42, 43, 44})
            random_test(config, seed);
    }
    invalidation_tests();
    std::cout << "Small-cloud contract, cache, tangency, adapter and random replay checks passed\n";
}

void check_workload(const fs::path &data, const std::string &selection)
{
    auto workloads = read_workload(data, selection);
    const auto variants = methods();
    std::size_t spheres = 0, configurations = 0;
    std::size_t missed = 0, extra = 0;
    bool logged = false;
    for (const auto &s : workloads)
    {
        if (s.condition != "stock")
            continue;
        std::vector<std::unique_ptr<Index>> indices;
        for (const auto &method : variants)
            indices.push_back(std::make_unique<Index>(method, s.p, s.frames[0]));
        const auto &trace = s.trace;
        for (std::size_t t = 0; t < s.frames.size(); ++t)
        {
            const auto prior = t ? t - 1 : 0;
            const auto &transition = s.transitions.at({prior, t});
            for (auto &index : indices)
            {
                index->update(s.frames[t], transition.delta);
                if (auto *tree = index->tree())
                    tree->verify(s.frames[t].points);
            }
            require(indices[2]->tree()->topology() == indices[3]->tree()->topology() &&
                        indices[2]->tree()->topology() == indices[4]->tree()->topology(), "Topology mismatch");
            std::vector<bool> answers(trace.stock_spheres);
            const auto failure = [&](std::size_t id, const Variant &method, bool expected, bool actual) {
                if (!logged)
                {
                    save_failure(data, s, prior, t, id, method.name, expected, actual);
                    logged = true;
                }
                (expected ? missed : extra)++;
            };
            for (std::size_t id = 0; id < trace.stock_spheres; ++id)
            {
                const auto &sphere = trace.spheres[id];
                std::vector<bool> output;
                for (auto &index : indices)
                    output.push_back(index->collides(sphere));
                bool expected = output.front();
                if (id % 127 == 0 || std::find(output.begin(), output.end(), !expected) != output.end())
                    expected = brute(s.frames[t].xyz, sphere, s.p.point_radius);
                for (std::size_t i = 0; i < output.size(); ++i)
                    if (output[i] != expected)
                        failure(id, variants[i], expected, output[i]);
                answers[id] = expected;
            }
            spheres += answers.size();
            for (std::size_t i = 1; trace.boundaries[i] <= trace.stock_spheres; ++i)
            {
                const auto start = trace.boundaries[i - 1], end = trace.boundaries[i];
                ++configurations;
                if (i % 127 != 1)
                    continue;
                const auto valid = std::none_of(answers.begin() + start, answers.begin() + end,
                                                [](bool collision) { return collision; });
                bool expected = true;
                for (auto j = start; j < end; ++j)
                    expected &= !brute(s.frames[t].xyz, trace.spheres[j], s.p.point_radius);
                if (valid != expected)
                    failure(start, {Method::kd, "configuration"}, !expected, !valid);
            }
        }
        std::cout << "Checked " << s.robot << ' ' << s.mode << ' ' << s.frames.size()
                  << " frames with " << trace.stock_spheres << " spheres per frame\n" << std::flush;
    }
    std::cout << spheres << " sphere answers, " << configurations << " configuration groups, "
              << missed << " missed and " << extra << " extra collisions\n";
    require(spheres && !missed && !extra, "Workload correctness gate failed");
}
}
