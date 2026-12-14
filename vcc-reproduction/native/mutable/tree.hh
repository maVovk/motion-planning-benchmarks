#pragma once

#include "types.hh"
#include <list>
#include <memory>
#include <unordered_map>
#include <unordered_set>

namespace mutable_cloud
{
enum class Policy { off, miss, eager, lazy, adaptive };
enum class SplitRule { exact, sample, geometry };
struct Settings
{
    std::size_t block = 32;
    double balance = .8;
    Policy policy = Policy::off;
    std::size_t threshold = 16;
    double budget = 1.;
    SplitRule split = SplitRule::exact;
    std::size_t eager_limit = 512 * 1024 * 1024;
    // -1 uses lazy-K until profiling and local history are available, 0 disables the group.
    std::array<int, 6> minimum_hits{-1, -1, -1, -1, -1, -1};
};

struct Counters
{
    std::size_t routes = 0, touched = 0, scanned = 0, splits = 0, merges = 0;
    std::size_t rebuilds = 0, root_rebuilds = 0, rebuilt_points = 0, median_fallbacks = 0;
    std::size_t nodes = 0, blocks = 0, hits = 0, misses = 0, invalidated_queries = 0;
    std::size_t built = 0, candidates = 0, invalidated = 0, evicted = 0, aborted = 0;
    std::size_t retired_hits = 0, candidate_blocks = 0, temporary_bytes = 0;
    std::uint64_t build_ns = 0, drop_ns = 0;
};
struct Memory
{
    std::size_t used = 0, reserved = 0, coordinates = 0, ids = 0, nodes = 0, lists = 0;
    std::size_t list_points = 0, depth = 0, leaves = 0, free_nodes = 0;
    std::size_t free_blocks = 0, leaf_capacity = 0, list_cells = 0;
};

struct PilotGroup
{
    std::size_t samples = 0, builds = 0, retired = 0;
    std::uint64_t ordinary_ns = 0, hit_ns = 0, build_ns = 0, drop_ns = 0;
};

class Tree
{
public:
    Tree(const Cloud &initial, float point_radius, float max_radius, Settings settings,
         bool instrument = false, bool verify_candidates = true);
    void apply(const Delta &delta);
    bool collides(const Sphere &sphere);
    void verify(const Cloud &expected) const;
    void set_max_radius(float radius);
    void profile_query(const Sphere &sphere, std::array<PilotGroup, 6> &pilot);
    Memory memory() const;
    std::uint64_t topology() const;
    Counters counters;
    bool record_list_events = false, record_invalidated_cells = false;
    std::array<PilotGroup, 6> *calibration = nullptr;
    std::vector<std::array<std::size_t, 4>> list_events;
    struct EagerLimit : std::runtime_error { using std::runtime_error::runtime_error; };

private:
    using Index = std::size_t;
    static constexpr auto none = std::numeric_limits<Index>::max();
    static constexpr auto lanes = vamp::FloatVectorWidth;
    struct History
    {
        std::size_t arrivals = 0, prediction = 0, candidates = 0;
        bool observed = false, size_known = false;
    };
    struct alignas(vamp::FloatVectorAlignment) Coordinates
    {
        std::array<std::array<float, lanes>, 3> axis;
    };
    struct Block
    {
        std::vector<Coordinates> xyz;
        std::vector<Id> ids;
        std::size_t size = 0;
        void push(const Point &p);
        Point point(std::size_t i) const;
        Record record(std::size_t i) const { return {point(i), ids[i]}; }
        void reserve(std::size_t count, bool with_ids);
        bool test(const Point &center, float threshold, std::size_t *visits) const;
        std::size_t bytes() const { return xyz.capacity() * sizeof(Coordinates) + ids.capacity() * sizeof(Id); }
    };
    struct Cache
    {
        Block block;
        std::list<Index>::iterator lru;
        std::size_t hits = 0;
        std::uint64_t generation = 0;
    };
    struct Node
    {
        Box hull;
        Index parent = none, left = none, right = none;
        float split = 0;
        int axis = 0;
        std::size_t size = 0, valid = 0, leaves = 1;
        std::uint64_t changed = 0, generation = 0, visits_frame = 0, blocked_frame = 0;
        std::size_t visits = 0;
        std::unique_ptr<Block> block;
        std::unique_ptr<Cache> cache;
        bool leaf() const { return left == none; }
    };

    using Iterator = Cloud::iterator;
    struct Partition { int axis; float split; Iterator middle; };
    Partition partition(Iterator first, Iterator last, const Box &hull, bool approximate);
    Index allocate(Index parent);
    void build(Index ix, Iterator first, Iterator last, const Partition *chosen = nullptr);
    void clear(Index ix);
    void release(Index ix);
    void refresh(Index ix);
    void gather(Index ix, Cloud &out) const;
    void trim(Index ix);
    void rebalance(Index ix);
    void invalidate(Index ix, const Box &cell, const Point &p);
    void invalidate_subtree(Index ix);
    void drop(Index ix, bool eviction);
    void materialize(Index ix, const Box &cell, bool eager);
    void fill_eager(Index ix, const Box &cell);
    bool candidates(Index ix, const Box &cell, Block &out, std::size_t limit) const;
    Index locate(const Point &p, Box *cell = nullptr) const;
    bool query(const Sphere &sphere, float threshold);
    static Box child_cell(Box cell, const Node &node, bool right);
    std::size_t block_target() const { return settings.block; }
    double candidate_threshold() const;
    std::size_t group(Index ix, std::size_t candidates) const;
    bool selective() const;
    bool ready(Index ix);
    std::size_t estimated_list_bytes(const Block &block) const;

    Settings settings;
    float point_radius, max_radius;
    bool instrument, verify_candidates;
    std::vector<Node> pool;
    std::vector<Index> free_nodes, stack;
    std::unordered_set<Id> live_ids;
    std::list<Index> lru;
    std::vector<Box> invalidated_cells;
    std::unordered_map<Index, History> history;
    std::size_t cache_bytes = 0, budget = 0;
    std::uint64_t frame = 1, generation = 0;
};
}
