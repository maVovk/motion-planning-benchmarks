#include "workload.hh"
#include <cstring>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <random>
#include <regex>
#include <set>
#include <sstream>
#include <unordered_map>
#include <vamp/collision/filter_centervox.hh>
#include <vamp/collision/environment.hh>
#include <vamp/planning/validate.hh>
#include <vamp/random/halton.hh>
#include <vamp/robots/fetch.hh>
#include <vamp/robots/panda.hh>
#include <vamp/robots/ur5.hh>

namespace mutable_cloud
{
namespace vc = vamp::collision;
namespace
{
constexpr int format_version = 1;
constexpr std::size_t primary_samples = 1024, extended_samples = 8192;
constexpr std::uint64_t hash_seed = 14695981039346656037ull;
constexpr auto hash_prime = 1099511628211ull;

template<class T> void update_hash(std::uint64_t &hash, const T &value)
{
    const auto *bytes = reinterpret_cast<const unsigned char *>(&value);
    for (std::size_t i = 0; i < sizeof(value); ++i)
        hash = (hash ^ bytes[i]) * hash_prime;
}

std::string hex(std::uint64_t value)
{
    std::ostringstream result;
    result << std::hex << std::setfill('0') << std::setw(16) << value;
    return result.str();
}

struct Npy
{
    std::ifstream in;
    std::vector<std::size_t> shape;
    std::size_t elements = 1;

    Npy(const fs::path &path, const std::string &dtype) : in(path, std::ios::binary)
    {
        require(bool(in), "Cannot open " + path.string());
        in.exceptions(std::ios::failbit | std::ios::badbit);
        std::array<unsigned char, 8> version;
        in.read(reinterpret_cast<char *>(version.data()), version.size());
        require(std::memcmp(version.data(), "\x93NUMPY", 6) == 0 &&
                    version[6] >= 1 && version[6] <= 3,
                "Invalid NPY signature or version");
        std::array<unsigned char, 4> count{};
        in.read(reinterpret_cast<char *>(count.data()), version[6] == 1 ? 2 : 4);
        const auto length = count[0] + (count[1] << 8) + (count[2] << 16) +
            (std::size_t(count[3]) << 24);
        require(length && length < 65536, "Invalid NPY header length");
        std::string header(length, '\0');
        in.read(header.data(), header.size());
        std::smatch m;
        require(std::regex_search(header, m, std::regex("'descr'\\s*:\\s*'([^']+)'")) &&
                    m[1] == dtype &&
                    std::regex_search(header, std::regex("'fortran_order'\\s*:\\s*False")) &&
                    std::regex_search(header, m, std::regex("'shape'\\s*:\\s*\\(([^)]*)\\)")),
                "Expected C-order NPY with dtype " + dtype);
        std::stringstream dimensions(m[1].str());
        std::string dimension;
        while (std::getline(dimensions, dimension, ','))
        {
            if (dimension.find_first_not_of(" \t") == std::string::npos)
                break;
            std::size_t used;
            const auto n = std::stoull(dimension, &used);
            require(dimension.find_first_not_of(" \t", used) == std::string::npos &&
                        n <= 100000000 && (n == 0 || elements <= 100000000 / n),
                    "NPY dimensions exceed limits");
            shape.push_back(n);
            elements *= n;
        }
        const auto start = in.tellg();
        const auto scalar_bytes = dtype == "<u8" ? 8 : 4;
        require(fs::file_size(path) == static_cast<std::uintmax_t>(start) + scalar_bytes * elements,
                "Incorrect NPY payload length");
    }

    template<class T> std::vector<T> read(std::size_t count)
    {
        std::vector<T> data(count);
        if (count)
            in.read(reinterpret_cast<char *>(data.data()), count * sizeof(T));
        return data;
    }
};

template<class T>
void write_npy(const fs::path &path, const std::vector<T> &data, const std::string &dtype,
               const std::string &dimensions)
{
    auto out = output(path, std::ios::binary);
    std::string header = "{'descr': '" + dtype + "', 'fortran_order': False, 'shape': (" + dimensions + "), }";
    header.append((64 - (10 + header.size() + 1) % 64) % 64, ' ');
    header += '\n';
    const char prefix[]{char(0x93), 'N', 'U', 'M', 'P', 'Y', 1, 0,
                        char(header.size() & 255), char(header.size() >> 8)};
    out.write(prefix, sizeof(prefix));
    out.write(header.data(), header.size());
    if (!data.empty())
        out.write(reinterpret_cast<const char *>(data.data()), data.size() * sizeof(T));
}

Json::Value point_json(const Point &point)
{
    Json::Value json(Json::arrayValue);
    for (auto v : point)
        json.append(v);
    return json;
}

Point json_point(const Json::Value &value)
{
    require(value.isArray() && value.size() == 3, "Expected XYZ in JSON");
    Point point;
    for (Json::ArrayIndex d = 0; d < 3; ++d)
    {
        require(value[d].isNumeric(), "Expected numerical XYZ in JSON");
        point[d] = value[d].asFloat();
        require(std::isfinite(point[d]), "Nonfinite coordinate");
    }
    return point;
}

template<class Robot>
Trace trace_for(Parameters &p)
{
    using Vector = vamp::FloatVector<>;
    const vc::Environment<Vector> empty;
    vamp::rng::Halton<Robot> halton;
    Trace trace;
    p.rmin = Robot::min_radius;
    p.rmax = Robot::max_radius;
    for (std::size_t i = 0; i < extended_samples; ++i)
    {
        if (i == primary_samples)
            trace.stock_spheres = trace.spheres.size();
        const auto config = halton.next();
        if (!vamp::planning::validate_motion<Robot, vamp::FloatVectorWidth, 1>(config, config, empty))
            continue;
        typename Robot::template Spheres<1> spheres;
        typename Robot::template ConfigurationBlock<1> block;
        for (std::size_t d = 0; d < Robot::dimension; ++d)
            block[d] = config[{0, d}];
        Robot::template sphere_fk<1>(block, spheres);
        for (std::size_t j = 0; j < Robot::n_spheres; ++j)
        {
            const Sphere sphere{{spheres.x[{j, 0}], spheres.y[{j, 0}], spheres.z[{j, 0}]}, spheres.r[{j, 0}]};
            require(sphere.radius >= p.rmin && sphere.radius <= p.rmax &&
                        std::all_of(sphere.center.begin(), sphere.center.end(),
                                    [](float x) { return std::isfinite(x); }), "Invalid FK sphere");
            trace.spheres.push_back(sphere);
        }
        trace.boundaries.push_back(trace.spheres.size());
        trace.samples.push_back(i);
    }
    require(trace.stock_spheres > 0, "Empty stock query trace");
    return trace;
}

Trace get_trace(const std::string &robot, Parameters &p)
{
    if (robot == "ur5")
        return trace_for<vamp::robots::UR5>(p);
    if (robot == "panda")
        return trace_for<vamp::robots::Panda>(p);
    require(robot == "fetch", "Unknown robot " + robot);
    return trace_for<vamp::robots::Fetch>(p);
}

using Ids = std::map<Point, std::vector<Id>>;
Cloud identify(Points &points, Ids &registry, Id &next)
{
    std::map<Point, std::size_t> seen;
    Cloud result;
    result.reserve(points.size());
    for (auto &p : points)
    {
        for (auto &x : p)
        {
            require(std::isfinite(x), "Nonfinite point");
            if (x == 0.f)
                x = 0.f;
        }
        auto &ids = registry[p];
        const auto occurrence = seen[p]++;
        if (occurrence == ids.size())
            ids.push_back(next++);
        result.push_back({p, ids[occurrence]});
    }
    return result;
}

Points filter(const Points &raw, const Parameters &p)
{
    return vc::filter_pointcloud_centervox(raw, p.voxel, p.range, p.origin, p.lo, p.hi);
}

std::vector<Id> ids_of(const Cloud &cloud)
{
    std::vector<Id> ids;
    ids.reserve(cloud.size());
    for (const auto &p : cloud)
        ids.push_back(p.id);
    return ids;
}

Json::Value write_cloud(const fs::path &out, const std::string &name, const Cloud &cloud)
{
    Points points;
    points.reserve(cloud.size());
    for (const auto &p : cloud)
        points.push_back(p.xyz);
    write_npy(out / (name + ".npy"), points, "<f4", std::to_string(cloud.size()) + ", 3");
    write_npy(out / (name + "-id.npy"), ids_of(cloud), "<u8", std::to_string(cloud.size()) + ",");
    Json::Value value;
    value["xyz"] = name + ".npy";
    value["id"] = name + "-id.npy";
    value["hash"] = hash(cloud);
    value["xyz_hash"] = hash(points);
    return value;
}

Frame read_cloud(const fs::path &out, const Json::Value &value)
{
    Npy xyz(out / value["xyz"].asString(), "<f4"), ids(out / value["id"].asString(), "<u8");
    require(xyz.shape.size() == 2 && xyz.shape[1] == 3 &&
                ids.shape == std::vector<std::size_t>{xyz.shape[0]}, "Invalid exported cloud shape");
    Frame frame;
    frame.xyz = xyz.read<Point>(xyz.shape[0]);
    const auto keys = ids.read<Id>(xyz.shape[0]);
    for (std::size_t i = 0; i < frame.xyz.size(); ++i)
        frame.points.push_back({frame.xyz[i], keys[i]});
    require(hash(frame.points) == value["hash"].asString(), "Cloud contents changed since export");
    return frame;
}

std::size_t raw_difference(const Points &a, const Points &b)
{
    require(a.size() == b.size(), "Raw frame size changed");
    std::size_t n = 0;
    for (std::size_t j = 0; j < a.size(); ++j)
        n += a[j] != b[j];
    return n;
}

using Cell = std::array<int, 3>;
Cell voxel(const Point &p, const Parameters &config)
{
    const auto width = grid_width(config);
    const auto scale = float(width) / (config.hi[0] - config.lo[0]);
    Cell cell;
    for (int d = 0; d < 3; ++d)
        cell[d] = static_cast<int>(std::clamp((p[d] - config.lo[d]) * scale, 0.f, float(width - 1)));
    return cell;
}

Transition transition(const Frame &source, const Frame &target, const Points &raw_s, const Points &raw_t,
                      const Parameters &p, const Trace &trace)
{
    Transition tr;
    tr.raw_changes = raw_difference(raw_s, raw_t);
    tr.raw_size = raw_s.size();
    std::unordered_map<Id, Point> previous, next;
    std::set<Cell> cells_s, cells_t;
    for (const auto &entry : source.points)
    {
        previous.emplace(entry.id, entry.xyz);
        cells_s.insert(voxel(entry.xyz, p));
    }
    for (const auto &entry : target.points)
    {
        next.emplace(entry.id, entry.xyz);
        cells_t.insert(voxel(entry.xyz, p));
    }
    std::map<Cell, std::size_t> edits;
    for (const auto &entry : source.points)
        if (!next.count(entry.id))
        {
            tr.delta.erase.push_back(entry);
            ++edits[voxel(entry.xyz, p)];
        }
    for (const auto &entry : target.points)
        if (!previous.count(entry.id))
        {
            tr.delta.insert.push_back(entry);
            ++edits[voxel(entry.xyz, p)];
        }
    for (const auto &entry : tr.delta.erase)
        require(previous.erase(entry.id) == 1, "Invalid deletion during delta replay");
    for (const auto &entry : tr.delta.insert)
        require(previous.emplace(entry.id, entry.xyz).second, "Invalid insertion during delta replay");
    require(previous == next, "Delta replay failed");
    // Independently validate the unlabelled multiset contract.
    std::map<Point, std::ptrdiff_t> multiplicity;
    for (const auto &x : source.xyz)
        ++multiplicity[x];
    for (const auto &x : tr.delta.erase)
        require(--multiplicity[x.xyz] >= 0, "Negative delta multiplicity");
    for (const auto &x : tr.delta.insert)
        ++multiplicity[x.xyz];
    for (const auto &x : target.xyz)
        --multiplicity[x];
    require(std::all_of(multiplicity.begin(), multiplicity.end(),
                        [](const auto &entry) { return entry.second == 0; }), "Incorrect delta multiplicity");
    tr.touched = edits.size();
    for (const auto &[cell, n] : edits)
    {
        ++tr.occupancy_changes[n];
        tr.kept += cells_s.count(cell) && cells_t.count(cell);
    }
    for (const auto &cell : cells_t)
        tr.gained += !cells_s.count(cell);
    for (const auto &cell : cells_s)
        tr.lost += !cells_t.count(cell);
    tr.flip_samples = std::min<std::size_t>(1024, trace.stock_spheres);
    for (std::size_t i = 0; i < tr.flip_samples; ++i)
    {
        const auto &query = trace.spheres[i * trace.stock_spheres / tr.flip_samples];
        tr.flips += brute(source.xyz, query, p.point_radius) != brute(target.xyz, query, p.point_radius);
    }
    return tr;
}

std::string ratio(std::size_t n, std::size_t d)
{
    if (!d)
        return "NA";
    std::ostringstream stream;
    stream << std::setprecision(12) << double(n) / d;
    return stream.str();
}

void write_stats(std::ostream &stats, const Series &series, std::size_t s, std::size_t t,
                 const Transition &tr)
{
    const auto &a = series.frames[s], &b = series.frames[t];
    stats << series.scene << ',' << series.robot << ',' << series.mode << ',' << series.condition << ','
          << series.seed << ',' << s << ',' << t << ',' << a.points.size() << ',' << b.points.size() << ','
          << tr.delta.erase.size() << ',' << tr.delta.insert.size() << ','
          << ratio(tr.delta.erase.size(), a.points.size()) << ',' << ratio(tr.delta.insert.size(), b.points.size())
          << ',' << tr.fraction(a, b) << ',' << tr.raw_changes << ',' << ratio(tr.raw_changes, tr.raw_size)
          << ',' << tr.touched << ',' << tr.gained << ',' << tr.lost << ',' << tr.kept << ',';
    for (const auto &[changes, count] : tr.occupancy_changes)
        stats << changes << ':' << count << '|';
    stats << ',' << tr.flips << ',' << tr.flip_samples << ',' << ratio(tr.flips, tr.flip_samples)
          << ',' << hash(a.xyz) << ',' << hash(b.xyz) << '\n';
}

void save_series(Json::Value &root, const fs::path &out, std::ostream &stats, const Series &series,
                 const std::vector<Points> &raw, const fs::path &stock_file, const Json::Value &meta,
                 bool adjacent_only = false)
{
    Json::Value entry = meta;
    const auto prefix = series.robot + "-" + series.mode + "-" + series.condition + "-" + std::to_string(series.seed);
    const auto &p = series.p;
    entry["robot"] = series.robot;
    entry["scene"] = series.scene;
    entry["mode"] = series.mode;
    entry["condition"] = series.condition;
    entry["seed"] = series.seed;
    entry["origin"] = point_json(p.origin);
    entry["lo"] = point_json(p.lo);
    entry["hi"] = point_json(p.hi);
    entry["range"] = p.range;
    entry["voxel"] = p.voxel;
    entry["point_radius"] = p.point_radius;
    entry["rmin"] = p.rmin;
    entry["rmax"] = p.rmax;
    entry["mvt_grid_width"] = Json::UInt64(grid_width(p));
    entry["stock_spheres"] = Json::UInt64(series.trace.stock_spheres);
    entry["trace"] = series.robot + "-trace.npy";
    entry["trace_offsets"] = series.robot + "-offsets.npy";
    entry["trace_samples"] = series.robot + "-samples.npy";
    entry["raw_file"] = stock_file.string();
    entry["frames"] = Json::arrayValue;
    entry["transitions"] = Json::arrayValue;
    for (std::size_t t = 0; t < series.frames.size(); ++t)
    {
        auto frame = write_cloud(out, prefix + "-frame-" + std::to_string(t), series.frames[t].points);
        if (stock_file.empty())
        {
            const auto name = prefix + "-raw-" + std::to_string(t) + ".npy";
            write_npy(out / name, raw[t], "<f4", std::to_string(raw[t].size()) + ", 3");
            frame["raw_xyz"] = name;
        }
        frame["frame"] = Json::UInt64(t);
        frame["raw_hash"] = hash(raw[t]);
        entry["frames"].append(frame);
        for (auto s : std::set<std::size_t>{adjacent_only && t ? t - 1 : 0, t ? t - 1 : 0})
        {
            auto tr = transition(series.frames[s], series.frames[t], raw[s], raw[t], p, series.trace);
            write_stats(stats, series, s, t, tr);
            const auto key = prefix + "-" + std::to_string(s) + "-" + std::to_string(t);
            Json::Value info;
            info["s"] = Json::UInt64(s);
            info["t"] = Json::UInt64(t);
            info["raw_changes"] = Json::UInt64(tr.raw_changes);
            info["raw_size"] = Json::UInt64(tr.raw_size);
            info["touched"] = Json::UInt64(tr.touched);
            info["gained"] = Json::UInt64(tr.gained);
            info["lost"] = Json::UInt64(tr.lost);
            info["kept"] = Json::UInt64(tr.kept);
            info["deleted"] = write_cloud(out, key + "-D", tr.delta.erase);
            info["inserted"] = write_cloud(out, key + "-I", tr.delta.insert);
            entry["transitions"].append(info);
        }
    }
    root["series"].append(entry);
}

void fill_frames(Series &series, const std::vector<Points> &raw, bool filtered_input = false)
{
    Ids registry;
    Id next = 0;
    series.frames.clear();
    for (const auto &cloud : raw)
    {
        auto xyz = filtered_input ? cloud : filter(cloud, series.p);
        auto points = identify(xyz, registry, next);
        series.frames.push_back({std::move(xyz), std::move(points)});
    }
}

std::vector<std::size_t> sweep_order(const Points &xyz, int axis, bool reverse)
{
    std::vector<std::size_t> order(xyz.size());
    std::iota(order.begin(), order.end(), 0);
    std::stable_sort(order.begin(), order.end(), [&](auto a, auto b) {
        return reverse ? xyz[a][axis] > xyz[b][axis] : xyz[a][axis] < xyz[b][axis];
    });
    return order;
}

void save_variants(Json::Value &root, const fs::path &out, std::ostream &stats, Series &series,
                   const std::vector<Points> &raw, const Json::Value &stock)
{
    const bool sweep = series.mode == "sweep";
    const auto n = raw.front().size();
    std::vector<std::size_t> order;
    int axis = 0;
    Point direction{};
    if (sweep)
    {
        direction = json_point(stock["translation_m"]);
        axis = direction[0] == 0 ? 0 : 1;
        order = sweep_order(raw.front(), axis, false);
        for (std::size_t j = 0; j < n; ++j)
            require((raw.front()[order[j]] != raw[1][order[j]]) == (j < n / 20), "Unexpected sweep order");
    }
    else
    {
        for (std::size_t j = 0; j < n; ++j)
            if (raw.front()[j] != raw[1][j])
                order.push_back(j);
        std::mt19937 rng(series.seed);
        std::shuffle(order.begin(), order.end(), rng);
    }

    const auto save = [&](Series &copy, const Points &donor, const std::vector<std::size_t> &ids,
                          const std::vector<double> &levels, const Points *first_step) {
        std::vector<Points> variants{raw.front()};
        Json::Value meta, percent(Json::arrayValue);
        percent.append(0.);
        for (auto p : levels)
        {
            auto frame = raw.front();
            const auto count = static_cast<std::size_t>(std::llround(n * p / 100));
            require(count <= ids.size(), "Insufficient donor IDs");
            for (std::size_t j = 0; j < count; ++j)
                frame[ids[j]] = donor[ids[j]];
            require(raw_difference(frame, raw.front()) == count, "Replacement count mismatch");
            if (first_step && p == 5)
                require(frame == *first_step, "Generated 5% frame differs from stock");
            variants.push_back(std::move(frame));
            percent.append(p);
        }
        meta["requested_percent"] = percent;
        const auto name = copy.robot + "-" + copy.mode + "-" + copy.condition + "-" +
            std::to_string(copy.seed) + "-order.npy";
        write_npy(out / name, std::vector<Id>(ids.begin(), ids.end()), "<u8", std::to_string(ids.size()) + ",");
        meta["replacement_order"] = name;
        fill_frames(copy, variants);
        save_series(root, out, stats, copy, variants, {}, meta);
    };

    Series variant{series.scene, series.robot, series.mode, "fine", series.seed, series.p, series.trace, {}, {}};
    save(variant, raw.back(), order, {.1, .5, 1., 2., 3., 5.}, &raw[1]);
    // The pilot scene is kept separate from the seed and direction controls.
    if (series.robot != "ur5")
        return;
    if (!sweep)
    {
        variant.condition = "resample-seed";
        order.resize(n);
        for (unsigned seed : {43, 44, 45})
        {
            variant.seed = seed;
            std::iota(order.begin(), order.end(), 0);
            std::mt19937 rng(seed);
            std::shuffle(order.begin(), order.end(), rng);
            save(variant, raw.back(), order, {5., 25., 50., 100.}, nullptr);
        }
    }
    else
    {
        variant.condition = "reverse-short-sweep";
        auto donor = raw.front();
        for (auto &p : donor)
            for (int d = 0; d < 3; ++d)
                p[d] += .5f * direction[d];
        save(variant, donor, sweep_order(raw.front(), axis, true), {5., 25., 50., 100.}, nullptr);
    }
}

void save_controls(Json::Value &root, const fs::path &out, std::ostream &stats,
                   const Series &series, const Points &base)
{
    Series copy{series.scene, series.robot, "control", "", series.seed, series.p, series.trace, {}, {}};
    const auto step = (series.p.hi[0] - series.p.lo[0]) / grid_width(series.p);
    const auto choose = [&](const Points &points, float shift, bool local, Point center, std::size_t count) {
        std::vector<Id> ids;
        for (std::size_t j = 0; j < points.size(); ++j)
        {
            auto p = points[j];
            p[0] += shift;
            bool inside = true;
            for (int d = 0; d < 3; ++d)
                inside &= p[d] >= series.p.lo[d] && p[d] <= series.p.hi[d];
            if (inside && p != points[j])
                ids.push_back(j);
        }
        require(ids.size() >= count, "Insufficient workspace-valid points for motion control");
        if (local)
            std::stable_sort(ids.begin(), ids.end(), [&](auto a, auto b) {
                return distance2(points[a], center) < distance2(points[b], center);
            });
        else
        {
            std::mt19937 rng(series.seed);
            std::shuffle(ids.begin(), ids.end(), rng);
        }
        ids.resize(count);
        return ids;
    };
    for (bool filtered : {false, true})
        for (bool local : {false, true})
            for (bool long_shift : {false, true})
            {
                const auto &input = filtered ? series.frames.front().xyz : base;
                const auto shift = (long_shift ? 2.f : .25f) * step;
                const auto ids = choose(input, shift, local, series.p.origin, input.size() / 20);
                auto target = input;
                for (auto id : ids)
                    target[id][0] += shift;
                copy.condition = std::string(filtered ? "filtered-" : "raw-") +
                    (local ? "local-" : "random-") + (long_shift ? "2vox" : "quarter-vox");
                const auto name = copy.condition + "-ids.npy";
                write_npy(out / name, ids, "<u8", std::to_string(ids.size()) + ",");
                Json::Value meta;
                meta["motion_ids"] = name;
                meta["translation_m"] = point_json({shift, 0, 0});
                meta["prefiltered"] = filtered;
                const std::vector<Points> raw{input, std::move(target)};
                fill_frames(copy, raw, filtered);
                if (filtered)
                {
                    const auto tr = transition(copy.frames[0], copy.frames[1], raw[0], raw[1], copy.p, copy.trace);
                    require(tr.delta.erase.size() == ids.size() && tr.delta.insert.size() == ids.size(),
                            "Filtered control did not retain the exact operation count");
                }
                save_series(root, out, stats, copy, raw, {}, meta);
            }
    copy.condition = "labelled-rigid-100";
    const auto ids = choose(base, .5f * step, true, series.p.origin, 200);
    std::vector<Points> raw;
    raw.reserve(101);
    for (unsigned i = 0; i <= 100; ++i)
    {
        auto frame = base;
        const float shift = (i == 100 ? 0.f : .25f * step * (1.f - std::cos(i * 6.28318530718f / 100.f)));
        for (auto id : ids)
            frame[id][0] = base[id][0] + shift;
        for (std::size_t j = 1; j < 20; ++j)
            require(std::abs(distance2(frame[ids[0]], frame[ids[j]]) -
                             distance2(base[ids[0]], base[ids[j]])) < 1e-6f, "Nonrigid control motion");
        raw.push_back(std::move(frame));
    }
    require(raw.front() == raw.back(), "Rigid group did not return to its initial pose");
    Json::Value meta;
    meta["motion_ids"] = "labelled-rigid-ids.npy";
    meta["motion"] = "Synthetic labelled group, x translation from original pose with cosine return";
    meta["max_translation_m"] = .5f * step;
    write_npy(out / meta["motion_ids"].asString(), ids, "<u8", std::to_string(ids.size()) + ",");
    fill_frames(copy, raw);
    require(copy.frames.front().xyz == copy.frames.back().xyz, "Filtered rigid replay did not restore frame 0");
    save_series(root, out, stats, copy, raw, {}, meta, true);
}
}

std::ofstream output(const fs::path &path, std::ios::openmode mode)
{
    std::ofstream out(path, mode);
    out.exceptions(std::ios::failbit | std::ios::badbit);
    return out;
}

Json::Value read_json(const fs::path &path)
{
    std::ifstream in(path);
    require(bool(in), "Cannot read " + path.string());
    Json::Value json;
    Json::CharReaderBuilder builder;
    builder["rejectDupKeys"] = true;
    std::string errors;
    const auto ok = Json::parseFromStream(builder, in, &json, &errors);
    require(ok, path.string() + " " + errors);
    return json;
}

void write_json(const fs::path &path, const Json::Value &value)
{
    auto out = output(path);
    out << value << '\n';
}

std::uint64_t hash_bytes(const void *data, std::size_t bytes)
{
    auto value = hash_seed;
    auto first = static_cast<const unsigned char *>(data);
    for (std::size_t i = 0; i < bytes; ++i)
        update_hash(value, first[i]);
    return value;
}

std::string hash(const Points &cloud)
{
    return hex(hash_bytes(cloud.data(), cloud.size() * sizeof(Point)));
}

std::string hash(const Cloud &cloud)
{
    auto value = hash_seed;
    for (const auto &p : cloud)
    {
        update_hash(value, p.xyz);
        update_hash(value, p.id);
    }
    return hex(value);
}

std::size_t grid_width(const Parameters &p)
{
    return static_cast<std::size_t>(std::min(65535.f,
        std::floor((p.hi[0] - p.lo[0]) / (p.rmax + p.point_radius))));
}

double Transition::fraction(const Frame &s, const Frame &t) const
{
    const auto n = s.points.size() + t.points.size();
    return n ? double(delta.erase.size() + delta.insert.size()) / n : 0.;
}

void export_workload(const fs::path &manifest, const fs::path &config, const fs::path &out,
                     const std::string &sha, bool controls)
{
    const std::uint16_t endian = 1;
    require(*reinterpret_cast<const unsigned char *>(&endian) == 1 &&
                sizeof(Point) == 12 && sizeof(Sphere) == 16, "Only little-endian float32 hosts are supported");
    const auto input = read_json(manifest), cfg = read_json(config);
    fs::create_directories(out);
    auto stats = output(out / "workload_stats.csv");
    stats << "scene,robot,mode,condition,seed,s,t,ns,nt,deleted,inserted,delete_fraction,insert_fraction,"
             "delta_fraction,raw_changes,raw_fraction,touched_voxels,gained_voxels,lost_voxels,kept_voxels,"
             "edits_per_voxel_histogram,answer_flips,answer_samples,answer_flip_fraction,source_hash,target_hash\n"
          << std::setprecision(12);
    Json::Value root;
    root["format_version"] = format_version;
    root["sha"] = sha;
    root["source_manifest"] = fs::absolute(manifest).string();
    root["workload_stats"] = "workload_stats.csv";
    root["config"] = cfg;
    root["units"] = "m";
    root["series"] = Json::arrayValue;
    root["additional_conditions"] = controls;
    std::map<std::string, std::string> raw_start, filtered_start;
    std::map<std::string, Trace> traces;
    require(input["baselines"].isArray() && !input["baselines"].empty(), "Missing manifest baselines");
    for (const auto &entry : input["baselines"])
    {
        Series series;
        series.scene = entry["scene"].asString();
        series.robot = entry["robot"].asString();
        series.mode = entry["mode"].asString();
        series.condition = "stock";
        series.seed = input["seed"].asUInt();
        const auto robot = cfg["robots"][series.robot];
        auto &p = series.p;
        p.origin = json_point(robot["origin"]);
        p.range = robot["range"].asFloat();
        p.voxel = cfg["centervox_step"].asFloat();
        p.point_radius = cfg["point_radius"].asFloat();
        require(p.range > 0 && p.voxel > 0 && p.point_radius >= 0, "Invalid filter parameters");
        for (int d = 0; d < 3; ++d)
        {
            p.lo[d] = static_cast<float>(robot["origin"][d].asDouble() - robot["range"].asDouble());
            p.hi[d] = static_cast<float>(robot["origin"][d].asDouble() + robot["range"].asDouble());
        }
        if (!traces.count(series.robot))
        {
            auto trace = get_trace(series.robot, p);
            write_npy(out / (series.robot + "-trace.npy"), trace.spheres, "<f4",
                      std::to_string(trace.spheres.size()) + ", 4");
            write_npy(out / (series.robot + "-offsets.npy"), trace.boundaries, "<u8",
                      std::to_string(trace.boundaries.size()) + ",");
            write_npy(out / (series.robot + "-samples.npy"), trace.samples, "<u8",
                      std::to_string(trace.samples.size()) + ",");
            traces.emplace(series.robot, std::move(trace));
        }
        else
        {
            const auto &saved = root["series"];
            for (const auto &old : saved)
                if (old["robot"].asString() == series.robot)
                {
                    p.rmin = old["rmin"].asFloat();
                    p.rmax = old["rmax"].asFloat();
                    break;
                }
        }
        series.trace = traces.at(series.robot);
        const auto path = fs::absolute(manifest.parent_path() / entry["file"].asString());
        Npy npy(path, "<f4");
        const auto n = entry["points_per_cloud"].asUInt64();
        require(npy.shape == std::vector<std::size_t>{21, n, 3} &&
                    entry["frames"].size() == 21 && n > 0, "Invalid stock shape");
        std::vector<Points> raw;
        for (std::size_t t = 0; t < 21; ++t)
        {
            auto frame = npy.read<Point>(n);
            for (auto &point : frame)
                for (auto &v : point)
                {
                    require(std::isfinite(v), "Nonfinite raw coordinate");
                    if (v == 0.f)
                        v = 0.f;
                }
            const auto &meta = entry["frames"][static_cast<Json::ArrayIndex>(t)];
            const auto changed = t ? raw_difference(raw.front(), frame) : 0;
            require(meta["frame"].asUInt64() == t && changed == n * t / 20 &&
                        changed == meta["changed_points"].asUInt64() &&
                        (t ? raw_difference(raw.back(), frame) : 0) == meta["changed_since_previous"].asUInt64() &&
                        std::abs(100. * changed / n - meta["actual_percent"].asDouble()) < 1e-6,
                    "Manifest frame count differs from raw data");
            raw.push_back(std::move(frame));
        }
        for (std::size_t j = 0; j < n; ++j)
        {
            bool moved = false;
            for (const auto &frame : raw)
            {
                require((!moved && frame[j] == raw.front()[j]) || frame[j] == raw.back()[j],
                        "Raw replacements are not nested");
                moved |= frame[j] != raw.front()[j];
            }
            require(moved, "Raw replacement ID never changed");
        }
        if (series.mode == "sweep")
        {
            const auto shift = json_point(entry["translation_m"]);
            for (std::size_t i = 0; i < n; ++i)
                for (int d = 0; d < 3; ++d)
                    require(raw.back()[i][d] == raw.front()[i][d] + shift[d], "Sweep endpoint differs from manifest");
        }
        fill_frames(series, raw);
        const auto raw_hash = hash(raw.front()), filtered_hash = hash(series.frames.front().xyz);
        require(raw_start.emplace(series.robot, raw_hash).first->second == raw_hash &&
                    filtered_start.emplace(series.robot, filtered_hash).first->second == filtered_hash,
                "Stock modes have different initial frames");
        Json::Value meta;
        meta["translation_m"] = entry["translation_m"];
        meta["file"] = entry["file"];
        save_series(root, out, stats, series, raw, path, meta);
        std::cout << "Exported " << series.robot << ' ' << series.mode << " with "
                  << series.frames.front().xyz.size() << " filtered points and "
                  << series.trace.stock_spheres << " stock spheres\n";
        if (controls)
        {
            save_variants(root, out, stats, series, raw, entry);
            if (series.robot == "ur5" && series.mode == "resample")
                save_controls(root, out, stats, series, raw.front());
        }
    }
    write_json(out / "viewer_manifest.json", root);
}

std::vector<Series> read_workload(const fs::path &out, const std::string &selection)
{
    const auto root = read_json(out / "viewer_manifest.json");
    require(root["format_version"].asInt() == format_version, "Unsupported workload format");
    std::vector<Series> all;
    for (const auto &row : root["series"])
    {
        Series s;
        s.scene = row["scene"].asString();
        s.robot = row["robot"].asString();
        s.mode = row["mode"].asString();
        s.condition = row["condition"].asString();
        s.seed = row["seed"].asUInt();
        if (!selection.empty() && selection != s.robot && selection != s.robot + "/" + s.mode &&
            selection != s.condition)
            continue;
        s.p = {json_point(row["origin"]), json_point(row["lo"]), json_point(row["hi"]),
               row["range"].asFloat(), row["voxel"].asFloat(), row["point_radius"].asFloat(),
               row["rmin"].asFloat(), row["rmax"].asFloat()};
        Npy spheres(out / row["trace"].asString(), "<f4"), offsets(out / row["trace_offsets"].asString(), "<u8"),
            indices(out / row["trace_samples"].asString(), "<u8");
        require(spheres.shape.size() == 2 && spheres.shape[1] == 4 &&
                    offsets.shape.size() == 1 && indices.shape.size() == 1 &&
                    offsets.elements == indices.elements + 1, "Invalid sphere trace");
        s.trace = {spheres.read<Sphere>(spheres.shape[0]), offsets.read<Id>(offsets.elements),
                   indices.read<Id>(indices.elements), row["stock_spheres"].asUInt64()};
        require(s.trace.stock_spheres <= s.trace.spheres.size() && !s.trace.boundaries.empty() &&
                    s.trace.boundaries.front() == 0 && s.trace.boundaries.back() == s.trace.spheres.size() &&
                    std::is_sorted(s.trace.boundaries.begin(), s.trace.boundaries.end()), "Invalid trace offsets");
        for (const auto &frame : row["frames"])
            s.frames.push_back(read_cloud(out, frame));
        for (const auto &edit : row["transitions"])
        {
            Transition tr;
            tr.delta = {read_cloud(out, edit["deleted"]).points, read_cloud(out, edit["inserted"]).points};
            tr.raw_changes = edit["raw_changes"].asUInt64();
            tr.raw_size = edit["raw_size"].asUInt64();
            tr.touched = edit["touched"].asUInt64();
            tr.gained = edit["gained"].asUInt64();
            tr.lost = edit["lost"].asUInt64();
            tr.kept = edit["kept"].asUInt64();
            s.transitions.emplace(std::make_pair(edit["s"].asUInt64(), edit["t"].asUInt64()), std::move(tr));
        }
        all.push_back(std::move(s));
    }
    require(!all.empty(), "No series matched the selection");
    return all;
}

void save_failure(const fs::path &out, const Series &series, std::size_t s, std::size_t t,
                  std::size_t id, const std::string &method, bool expected, bool actual)
{
    const auto &q = series.trace.spheres.at(id);
    Json::Value value;
    value["robot"] = series.robot;
    value["mode"] = series.mode;
    value["condition"] = series.condition;
    value["scene"] = series.scene;
    value["seed"] = series.seed;
    value["s"] = Json::UInt64(s);
    value["t"] = Json::UInt64(t);
    value["query_id"] = Json::UInt64(id);
    value["method"] = method;
    value["center"] = point_json(q.center);
    value["radius"] = q.radius;
    value["point_radius"] = series.p.point_radius;
    value["expected"] = expected;
    value["actual"] = actual;
    const double r = double(q.radius) + series.p.point_radius;
    double nearest = std::numeric_limits<double>::infinity();
    for (const auto &p : series.frames[t].xyz)
    {
        double d2 = 0;
        for (int d = 0; d < 3; ++d)
        {
            const auto gap = double(p[d]) - q.center[d];
            d2 += gap * gap;
        }
        nearest = std::min(nearest, d2);
    }
    value["double_predicate"] = nearest <= r * r;
    value["nearest_squared_double"] = nearest;
    value["target_hash"] = hash(series.frames[t].xyz);
    value["sha"] = read_json(out / "viewer_manifest.json")["sha"];
    write_json(out / "mismatch.json", value);
}
}
