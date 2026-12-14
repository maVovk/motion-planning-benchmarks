#include <chrono>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vamp/planning/rrtc.hh>
#include <vamp/planning/simplify.hh>
#include <vamp/random/halton.hh>
#include <vamp/collision/filter.hh>
#include <vamp/collision/filter_centervox.hh>
#include <vamp/robots/ur5.hh>
#include <vamp/robots/panda.hh>
#include <vamp/robots/fetch.hh>

namespace vc = vamp::collision;
namespace vp = vamp::planning;
using Clock = std::chrono::steady_clock;
using Points = std::vector<vc::Point>;

template <class T>
void read_array(std::istream &in, T *data, size_t count)
{
    in.read(reinterpret_cast<char *>(data), sizeof(T) * count);
}

template <class Robot>
void run(std::istream &in, std::ostream &out, bool capt, size_t count)
{
    constexpr auto lanes = vamp::FloatVectorWidth;
    using Planner = vp::RRTC<Robot, lanes, Robot::resolution>;
    using Environment = vc::Environment<vamp::FloatVector<lanes>>;
    using Config = typename Robot::Configuration;
    auto read_config = [&]() {
        typename Robot::ConfigurationArray q;
        read_array(in, q.data(), q.size());
        return Config(q);
    };

    vc::Point origin, lo, hi;
    float radius, point_radius;
    for (auto *p : {&origin, &lo, &hi})
        read_array(in, p->data(), 3);
    read_array(in, &radius, 1);
    read_array(in, &point_radius, 1);

    vp::RRTCSettings settings;
    settings.range = std::string(Robot::name) == "ur5" ? 1.5f : 1.f;
    settings.max_iterations = settings.max_samples = 1000000;
    vp::SimplifySettings simplify;
    auto sampler = std::make_shared<vamp::rng::Halton<Robot>>();
    out << "scene,index,valid,solved,raw_points,filtered_points,filter_ns,build_ns,plan_ns,simplify_ns,iterations\n";
    for (size_t i = 0; i < count; ++i)
    {
        std::string scene;
        size_t index, n, ng;
        bool valid;
        in >> scene >> index >> valid >> n >> ng;
        if (in.get() != '\n' || n > 10000000 || ng > 100000 || (valid && (!ng || !n)))
            throw std::runtime_error("Invalid problem header");
        out << scene << ',' << index << ',' << valid;
        if (!valid)
        {
            out << ",,,,,,,,\n";
            continue;
        }
        auto start = read_config();
        std::vector<Config> goals;
        for (size_t j = 0; j < ng; ++j)
            goals.push_back(read_config());
        Points raw(n);
        read_array(in, raw.data(), n);

        auto t = Clock::now();
        auto filtered = capt ? vc::filter_pointcloud(raw, .02f, radius, origin, lo, hi, true)
                             : vc::filter_pointcloud_centervox(raw, .031f, radius, origin, lo, hi);
        auto filter_ns = vamp::utils::get_elapsed_nanoseconds(t);
        if (filtered.size() < 2)
            throw std::runtime_error("Insufficient filtered points");
        vc::Environment<float> env;
        t = Clock::now();
        if (capt)
            env.pointclouds.emplace_back(filtered, Robot::min_radius, Robot::max_radius, point_radius);
        else
            env.pointclouds_mvt.emplace_back(filtered, Robot::max_radius, lo, hi, point_radius);
        auto build_ns = vamp::utils::get_elapsed_nanoseconds(t);

        sampler->reset();
        auto result = Planner::solve(start, goals, Environment(env), settings, sampler);
        const bool solved = result.path.size() >= 2;
        out << ',' << solved << ',' << n << ',' << filtered.size() << ',' << filter_ns << ','
            << build_ns << ',' << result.nanoseconds << ',';
        if (solved)
            out << vp::simplify<Robot, lanes, Robot::resolution>(
                       result.path, Environment(env), simplify, sampler).nanoseconds;
        out << ',' << result.iterations << '\n';
    }
}

int main(int argc, char **argv) try
{
    if (argc != 4 || (std::string(argv[2]) != "capt" && std::string(argv[2]) != "mvt"))
        throw std::runtime_error("Usage: benchmark INPUT.bin capt|mvt OUTPUT.csv");
    std::ifstream in(argv[1], std::ios::binary);
    in.exceptions(std::ios::failbit | std::ios::badbit);
    std::string version, robot;
    size_t count;
    in >> version >> robot >> count;
    if (version != "VCC1" || in.get() != '\n' || !count)
        throw std::runtime_error("Invalid input header");
    std::ofstream out(argv[3]);
    out.exceptions(std::ios::failbit | std::ios::badbit);
    const bool capt = std::string(argv[2]) == "capt";
    if (robot == "ur5") run<vamp::robots::UR5>(in, out, capt, count);
    else if (robot == "panda") run<vamp::robots::Panda>(in, out, capt, count);
    else if (robot == "fetch") run<vamp::robots::Fetch>(in, out, capt, count);
    else throw std::runtime_error("Unknown robot");
    out.close();
}
catch (const std::exception &error)
{
    std::cerr << error.what() << '\n';
    return 1;
}
