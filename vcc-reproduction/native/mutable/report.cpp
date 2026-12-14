#include "experiments.hh"
#include <iomanip>
#include <limits>
#include <random>
#include <sstream>

namespace mutable_cloud
{
namespace
{
using Row = std::map<std::string, std::string>;
using Numbers = std::vector<double>;
std::vector<std::string> split(const std::string &line)
{
    std::vector<std::string> columns;
    std::stringstream stream(line);
    std::string item;
    while (std::getline(stream, item, ','))
        columns.push_back(item);
    return columns;
}

template<class Function> void read_table(const fs::path &path, Function &&visit)
{
    std::ifstream input(path);
    std::string line;
    require(bool(std::getline(input, line)), "No CSV header in " + path.string());
    const auto header = split(line);
    Row row;
    for (const auto &name : header)
        row.emplace(name, "");
    std::vector<std::string *> destinations;
    for (const auto &name : header)
        destinations.push_back(&row.at(name));
    while (std::getline(input, line))
    {
        const auto cells = split(line);
        require(cells.size() == header.size(), "Invalid CSV row in " + path.string());
        for (std::size_t j = 0; j < header.size(); ++j)
            *destinations[j] = cells[j];
        visit(row);
    }
}

double number(const Row &r, const std::string &field)
{
    return std::stod(r.at(field));
}

double percentile(Numbers values, double p)
{
    if (values.empty())
        return std::numeric_limits<double>::quiet_NaN();
    std::sort(values.begin(), values.end());
    const auto at = p * (values.size() - 1);
    const auto low = static_cast<std::size_t>(at);
    return values[low] + (values[static_cast<std::size_t>(std::ceil(at))] - values[low]) * (at - low);
}

std::pair<double, double> bootstrap(const Numbers &values)
{
    if (values.size() < 3)
        return {NAN, NAN};
    std::mt19937 rng(6174);
    std::uniform_int_distribution<std::size_t> draw(0, values.size() - 1);
    Numbers medians, sample(values.size());
    medians.reserve(2000);
    for (int i = 0; i < 2000; ++i)
    {
        for (auto &value : sample)
            value = values[draw(rng)];
        medians.push_back(percentile(sample, .5));
    }
    return {percentile(medians, .025), percentile(medians, .975)};
}

using Key = std::array<std::string, 11>;
Key case_key(const Row &row)
{
    return {row.at("sha"), row.at("experiment"), row.at("scene"), row.at("robot"), row.at("mode"),
            row.at("condition"), row.at("seed"), row.at("s"), row.at("t"), row.at("Q"), row.at("order")};
}

struct Samples
{
    std::map<int, double> frame;
    Numbers index, queries, initial, prior;
    double delta = 0, bytes = 0, list_bytes = 0, hits = 0, builds = 0, filled = 0;
};

struct Dot { double x, y; };
using Lines = std::map<std::string, std::vector<Dot>>;

std::string xml(std::string value)
{
    std::string result;
    for (auto c : value)
    {
        if (c == '&')
            result += "&amp;";
        else if (c == '<')
            result += "&lt;";
        else
            result += c;
    }
    return result;
}

void plot(const fs::path &out, const std::string &title, const std::string &xlabel,
          const std::string &ylabel, const std::map<std::string, Lines> &panels, bool connected)
{
    const int width = 1120, panel_width = 550, panel_height = 260;
    const int height = 72 + panel_height * std::max<std::size_t>(1, (panels.size() + 1) / 2);
    auto svg = output(out);
    svg << "<svg xmlns='http://www.w3.org/2000/svg' width='" << width << "' height='" << height
        << "' viewBox='0 0 " << width << ' ' << height << "'>\n"
        << "<rect width='100%' height='100%' fill='white'/>\n";
    const auto label = [&](double x, double y, const std::string &value, int size = 12) {
        svg << "<text x='" << x << "' y='" << y << "' font-family='sans-serif' font-size='" << size
            << "' fill='#1d2939'>" << xml(value) << "</text>\n";
    };
    label(22, 30, title, 22);
    if (panels.empty())
        label(22, 60, "No measurements for this experiment");
    const std::array<const char *, 10> colors{
        "#2563eb", "#c2410c", "#047857", "#7c3aed", "#be185d", "#475569", "#0e7490", "#854d0e", "#57534e", "#4338ca"};
    std::size_t panel = 0;
    for (const auto &[name, lines] : panels)
    {
        const auto x0 = 66 + panel_width * (panel % 2);
        const auto y0 = 80 + panel_height * (panel / 2);
        ++panel;
        const double w = 350, h = 146;
        double maxx = 0, maxy = 0;
        for (const auto &[method, dots] : lines)
            for (const auto &p : dots)
            {
                maxx = std::max(maxx, p.x);
                maxy = std::max(maxy, p.y);
            }
        if (!maxx)
            maxx = 1;
        if (!maxy)
            maxy = 1;
        label(x0, y0 - 11, name, 13);
        const auto tick = [](double x) {
            std::ostringstream stream;
            stream << std::setprecision(3) << x;
            return stream.str();
        };
        for (int j = 0; j <= 4; ++j)
        {
            const auto y = y0 + j * h / 4;
            const auto x = x0 + j * w / 4;
            svg << "<path d='M " << x0 << ' ' << y << " h " << w << " M " << x << ' ' << y0
                << " v " << h << "' fill='none' stroke='#e2e8f0'/>\n";
            label(x0 - 52, y + 4, tick(maxy * (1. - j / 4.)));
            label(x - 8, y0 + h + 18, tick(maxx * j / 4.));
        }
        label(x0, y0 + h + 39, xlabel + " / " + ylabel);
        std::size_t series = 0;
        for (const auto &[method, dots] : lines)
        {
            auto values = dots;
            std::stable_sort(values.begin(), values.end(), [](const Dot &a, const Dot &b) { return a.x < b.x; });
            const auto color = colors[series % colors.size()];
            const auto x = [&](const Dot &p) { return x0 + w * p.x / maxx; };
            const auto y = [&](const Dot &p) { return y0 + h - h * p.y / maxy; };
            if (connected)
            {
                svg << "<polyline fill='none' stroke='" << color << "' stroke-width='1.5' points='";
                for (const auto &p : values)
                    svg << x(p) << ',' << y(p) << ' ';
                svg << "'/>\n";
            }
            for (const auto &p : values)
                svg << "<circle cx='" << x(p) << "' cy='" << y(p) << "' r='2.6' fill='" << color << "'/>\n";
            if (series < 11)
            {
                svg << "<circle cx='" << x0 + w + 13 << "' cy='" << y0 + 13 * series - 3
                    << "' r='3' fill='" << color << "'/>\n";
                label(x0 + w + 22, y0 + 13 * series, method, 10);
            }
            ++series;
        }
    }
    svg << "</svg>\n";
}

template<class T>
std::vector<std::string> baselines(const std::map<std::string, T> &variants)
{
    if (!variants.count("B-adaptive"))
        return {"CAPT", "MVT", "A"};
    std::vector<std::string> references{"A"};
    for (const auto &[method, samples] : variants)
        if (method.rfind("B-lazy-", 0) == 0)
            references.push_back(method);
    return references;
}

double median_frame(const Samples &samples)
{
    Numbers values;
    for (auto [repeat, time] : samples.frame)
        values.push_back(time);
    return percentile(values, .5);
}
}

std::size_t best_fixed_k(const fs::path &fixed)
{
    std::map<std::size_t, Numbers> speedups;
    read_table(fixed / "summary.csv", [&](const Row &row) {
        const auto &method = row.at("method");
        if (row.at("experiment") == "E4" && row.at("condition") == "stock" &&
            row.at("robot") != "fetch" && row.at("baseline") == "A" &&
            method.rfind("B-lazy-", 0) == 0)
            speedups[std::stoul(method.substr(7))].push_back(number(row, "paired_median_speedup"));
    });
    require(speedups.size() == 4, "Aggregate a complete fixed-K E4 training run before adaptive");
    std::size_t best = 16;
    double score = -1;
    for (const auto &[k, observations] : speedups)
    {
        const auto speedup = percentile(observations, .5);
        if (speedup > score)
        {
            best = k;
            score = speedup;
        }
    }
    return best;
}

void pilot_distributions(const fs::path &out)
{
    using Group = std::array<std::string, 5>;
    std::map<Group, std::map<std::size_t, std::size_t>> histograms;
    const auto events = out / "list_events.csv";
    if (!fs::exists(events))
        return;
    const std::array<std::string, 4> names{
        "built_candidates", "hits_before_invalidation", "hits_before_eviction", "candidates_before_abort"};
    read_table(events, [&](const Row &r) {
        if (r.at("experiment") != "E0")
            return;
        const auto kind = std::stoul(r.at("event"));
        if (kind >= names.size())
            return;
        const Group group{r.at("robot"), r.at("mode"), r.at("method"), r.at("step"), names[kind]};
        const auto value = std::stoul(r.at(kind == 1 || kind == 2 ? "hits" : "candidates"));
        ++histograms[group][value];
    });
    read_table(out / "results.csv", [&](const Row &r) {
        if (r.at("experiment") != "E0" || r.at("repeat") != "-1" || r.at("status") != "ok")
            return;
        const Group group{r.at("robot"), r.at("mode"), r.at("method"), "1", "candidate_simd_blocks_per_packet"};
        ++histograms[group][std::stoul(r.at("candidate_blocks"))];
    });
    if (histograms.empty())
        return;
    auto csv = output(out / "pilot_distribution.csv");
    csv << "robot,mode,method,step,metric,value,count\n";
    for (const auto &[group, histogram] : histograms)
        for (const auto &[value, count] : histogram)
        {
            for (const auto &key : group)
                csv << key << ',';
            csv << value << ',' << count << '\n';
        }
}

void aggregate(const fs::path &out)
{
    pilot_distributions(out);
    std::map<Key, std::map<std::string, Samples>> cases;
    using Sequence = std::array<std::string, 4>;
    struct Long
    {
        Numbers frame, forward;
        std::map<int, double> cycles;
        double initial = 0;
    };
    std::map<Sequence, std::map<std::string, Long>> sequences;
    std::map<std::string, Lines> step_graph;
    read_table(out / "results.csv", [&](const Row &row) {
        if (row.at("status") != "ok")
            return;
        const auto repeat = std::stoi(row.at("repeat"));
        const auto &method = row.at("method");
        const auto key = case_key(row);
        if (row.at("experiment") == "E2")
        {
            const Sequence sequence{key[3], key[4], key[5], key[6]};
            auto &long_run = sequences[sequence][method];
            const auto name = key[3] + " " + key[4] + " " + key[5];
            const auto step = number(row, "step");
            if (repeat >= 0)
            {
                const auto time = number(row, "frame_ns");
                long_run.frame.push_back(time);
                if (step <= 20)
                    long_run.forward.push_back(time);
                long_run.initial += number(row, "initial_ns");
                long_run.cycles[std::stoi(row.at("cycle"))] += time;
                step_graph[name + " latency (ms)"][method].push_back({step, time / 1e6});
            }
            else
                step_graph[name + " memory (MiB)"][method].push_back(
                    {step, number(row, "reserved_bytes") / (1024 * 1024)});
            return;
        }
        auto &samples = cases[key][method];
        samples.delta = number(row, "delta_fraction");
        if (repeat < 0)
        {
            samples.bytes = number(row, "reserved_bytes");
            samples.list_bytes = number(row, "list_bytes");
            samples.hits = number(row, "hits");
            samples.builds = number(row, "built");
            const auto prior = row.find("prior_lists");
            samples.filled = prior == row.end() ? number(row, "list_cells") : std::stod(prior->second);
            return;
        }
        samples.frame.emplace(repeat, number(row, "frame_ns"));
        samples.index.push_back(number(row, "index_ns"));
        samples.queries.push_back(number(row, "queries_ns"));
        samples.initial.push_back(number(row, "initial_ns"));
        samples.prior.push_back(number(row, "prior_ns"));
    });
    auto summary = output(out / "summary.csv");
    summary << "sha,experiment,scene,robot,mode,condition,seed,s,t,Q,order,method,n,delta_fraction,median_index_ns,"
               "median_queries_ns,median_frame_ns,median_initial_ns,median_prior_ns,reserved_bytes,list_bytes,list_hits,lists_built,"
               "baseline,paired_median_speedup,ci_low,ci_high,conclusion\n" << std::setprecision(12);
    auto runtime = output(out / "frame_runtime_ci.csv");
    runtime << "sha,scene,robot,mode,condition,seed,s,t,Q,method,repeats,delta_percent,median_frame_ns,"
               "ci_low_ns,ci_high_ns\n" << std::setprecision(12);
    auto faster = output(out / "rebuild_wins.csv");
    faster << "robot,mode,condition,seed,target,Q,order,faster_rebuild,compared_to,paired_speedup,ci_low,ci_high\n";
    std::map<std::string, Lines> frames, updates, queries, reuse, tradeoff;
    using Curve = std::array<std::string, 5>;
    std::map<Curve, std::vector<std::tuple<double, std::string, std::string>>> leaders;
    for (const auto &[key, variants] : cases)
    {
        double best = std::numeric_limits<double>::infinity();
        std::string leader;
        for (const auto &[method, samples] : variants)
        {
            if (samples.frame.empty())
                continue;
            const auto time = median_frame(samples);
            if (key[1] == "E1" && key[10] == "halton" && (key[5] == "stock" || key[5] == "fine"))
            {
                Numbers observations;
                for (const auto &[repeat, elapsed] : samples.frame)
                    observations.push_back(elapsed);
                const auto [low, high] = bootstrap(observations);
                runtime << key[0];
                for (std::size_t j = 2; j < 10; ++j)
                    runtime << ',' << key[j];
                runtime << ',' << method << ',' << observations.size() << ',' << 100 * samples.delta
                        << ',' << time << ',' << low << ',' << high << '\n';
            }
            if (time < best)
            {
                best = time;
                leader = method;
            }
            for (const auto &baseline : baselines(variants))
            {
                Numbers ratios;
                const auto base = variants.find(baseline);
                if (base != variants.end())
                    for (auto [repeat, elapsed] : samples.frame)
                    {
                        const auto it = base->second.frame.find(repeat);
                        if (it != base->second.frame.end() && elapsed > 0)
                            ratios.push_back(it->second / elapsed);
                    }
                const auto speedup = percentile(ratios, .5);
                const auto [low, high] = bootstrap(ratios);
                const auto conclusion = low > 1 ? "faster" : high < 1 ? "slower" : "uncertain";
                for (const auto &value : key)
                    summary << value << ',';
                summary << method << ',' << samples.frame.size() << ',' << samples.delta << ','
                        << percentile(samples.index, .5) << ',' << percentile(samples.queries, .5) << ','
                        << time << ',' << percentile(samples.initial, .5) << ',' << percentile(samples.prior, .5)
                        << ',' << samples.bytes << ',' << samples.list_bytes << ',' << samples.hits << ',' << samples.builds << ',' << baseline
                        << ',' << speedup << ',' << low << ',' << high << ',' << conclusion << '\n';
                const bool rebuilt = baseline == "CAPT" || baseline == "MVT";
                if (key[1] == "E1" && rebuilt && (method == "A" || method == "B-lazy-16") && speedup < 1)
                    faster << key[3] << ',' << key[4] << ',' << key[5] << ',' << key[6] << ',' << key[8] << ','
                           << key[9] << ',' << key[10] << ',' << baseline << ',' << method << ',' << 1 / speedup
                           << ',' << 1 / high << ',' << 1 / low << '\n';
                if (key[1] == "E3" && !rebuilt && method.rfind("B-", 0) == 0 && std::isfinite(speedup))
                {
                    const auto lists_available = samples.builds + samples.filled;
                    reuse[key[3] + " " + key[4]][method].push_back(
                        {lists_available ? samples.hits / lists_available : 0., speedup});
                }
            }
            const auto panel = key[3] + " " + key[4] + " Q=" + key[9];
            if (key[1] == "E1" && key[5] == "stock" && key[10] == "halton")
            {
                const auto delta = 100 * samples.delta;
                frames[panel][method].push_back({delta, time / 1e6});
                updates[panel][method].push_back({delta, percentile(samples.index, .5) / 1e6});
                queries[panel][method].push_back({delta, percentile(samples.queries, .5) / 1e6});
            }
            if (key[1] == "E4" && key[5] == "stock" &&
                (method == "A" || method.rfind("B-", 0) == 0))
                tradeoff[panel][method].push_back({samples.list_bytes / (1024 * 1024), time / 1e6});
        }
        if (key[1] == "E1" && key[10] == "halton" && !leader.empty())
            leaders[{key[3], key[4], key[5], key[6], key[9]}].emplace_back(
                variants.at(leader).delta, key[8], leader);
    }

    auto crossings = output(out / "leader_changes.csv");
    crossings << "robot,mode,condition,seed,Q,left_delta,right_delta,left_target,right_target,left_method,right_method\n";
    for (auto &[key, points] : leaders)
    {
        std::sort(points.begin(), points.end());
        for (std::size_t j = 1; j < points.size(); ++j)
        {
            const auto &[left, s, previous] = points[j - 1];
            const auto &[right, t, next] = points[j];
            if (previous != next)
            {
                for (const auto &value : key)
                    crossings << value << ',';
                crossings << left << ',' << right << ',' << s << ',' << t << ',' << previous << ',' << next << '\n';
            }
        }
    }
    auto tails = output(out / "sequence_summary.csv");
    tails << "robot,mode,condition,seed,method,steps,initial_ns,total_ns,first20_total_ns,first20_median_ns,"
             "median_ns,p95_ns,p99_ns,baseline,paired_median_cycle_speedup,ci_low,ci_high\n";
    for (const auto &[sequence, variants] : sequences)
        for (const auto &[method, run] : variants)
            for (const auto &baseline : baselines(variants))
            {
                const auto reference = variants.find(baseline);
                Numbers ratios;
                if (reference != variants.end())
                    for (const auto &[cycle, elapsed] : run.cycles)
                    {
                        const auto it = reference->second.cycles.find(cycle);
                        if (it != reference->second.cycles.end() && elapsed > 0)
                            ratios.push_back(it->second / elapsed);
                    }
                const auto [low, high] = bootstrap(ratios);
                for (const auto &part : sequence)
                    tails << part << ',';
                tails << method << ',' << run.frame.size() << ',' << run.initial << ','
                      << std::accumulate(run.frame.begin(), run.frame.end(), run.initial) << ','
                      << std::accumulate(run.forward.begin(), run.forward.end(), run.initial) << ','
                      << percentile(run.forward, .5) << ',' << percentile(run.frame, .5) << ','
                      << percentile(run.frame, .95) << ',' << percentile(run.frame, .99) << ',' << baseline
                      << ',' << percentile(ratios, .5) << ',' << low << ',' << high << '\n';
            }

    plot(out / "frame-vs-delta.svg", "Frame time across filtered changes", "Changed points (%)", "Frame time (ms)", frames, true);
    plot(out / "index-vs-delta.svg", "Index maintenance across filtered changes", "Changed points (%)",
         "Index time (ms)", updates, true);
    plot(out / "queries-vs-delta.svg", "Query time across filtered changes", "Changed points (%)",
         "Query time (ms)", queries, true);
    plot(out / "reuse-vs-speedup.svg", "List reuse and speedup relative to A", "Hits per available list", "Speedup (×)", reuse, false);
    plot(out / "sequence-latency-memory.svg", "Continuous transitions", "Step", "Latency or reserved memory", step_graph, true);
    plot(out / "list-memory-tradeoff.svg", "Frame time and reserved list memory", "List memory (MiB)", "Frame time (ms)", tradeoff, false);
}
}
