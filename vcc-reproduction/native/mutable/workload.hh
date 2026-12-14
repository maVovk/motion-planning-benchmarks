#pragma once

#include "types.hh"
#include <filesystem>
#include <fstream>
#include <map>
#include <json/json.h>

namespace mutable_cloud
{
namespace fs = std::filesystem;
struct Parameters
{
    Point origin, lo, hi;
    float range, voxel, point_radius, rmin, rmax;
};

struct Trace
{
    std::vector<Sphere> spheres;
    std::vector<std::uint64_t> boundaries{0}, samples;
    std::size_t stock_spheres = 0;
};

struct Frame
{
    Points xyz;
    Cloud points;
};

struct Transition
{
    Delta delta;
    std::size_t raw_changes = 0, raw_size = 0;
    std::size_t touched = 0, gained = 0, lost = 0, kept = 0;
    std::map<std::size_t, std::size_t> occupancy_changes;
    std::size_t flips = 0, flip_samples = 0;
    double fraction(const Frame &s, const Frame &t) const;
};

struct Series
{
    std::string scene, robot, mode, condition;
    unsigned seed;
    Parameters p;
    Trace trace;
    std::vector<Frame> frames;
    std::map<std::pair<std::size_t, std::size_t>, Transition> transitions;
};

Json::Value read_json(const fs::path &path);
void write_json(const fs::path &path, const Json::Value &value);
std::ofstream output(const fs::path &path, std::ios::openmode mode = std::ios::out);
void export_workload(const fs::path &manifest, const fs::path &config, const fs::path &out,
                     const std::string &sha, bool controls);
std::vector<Series> read_workload(const fs::path &out, const std::string &selection = "");
void save_failure(const fs::path &out, const Series &series, std::size_t s, std::size_t t,
                  std::size_t id, const std::string &method, bool expected, bool actual);
std::uint64_t hash_bytes(const void *data, std::size_t bytes);
std::string hash(const Points &cloud);
std::string hash(const Cloud &cloud);
std::size_t grid_width(const Parameters &p);
}
