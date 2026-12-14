#include "tree.hh"
#include <chrono>
#include <numeric>
#include <tuple>
#include <unordered_map>

namespace mutable_cloud
{
namespace
{
using Clock = std::chrono::steady_clock;
std::uint64_t elapsed(Clock::time_point start)
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - start).count();
}
constexpr auto lru_entry_bytes = sizeof(std::size_t) + 2 * sizeof(void *);
}

void Tree::Block::reserve(std::size_t count, bool with_ids)
{
    xyz.reserve((count + lanes - 1) / lanes);
    if (with_ids)
        ids.reserve(count);
}

void Tree::Block::push(const Point &p)
{
    if (size % lanes == 0)
    {
        Coordinates row;
        for (auto &axis : row.axis)
            axis.fill(Box::inf);
        xyz.push_back(row);
    }
    for (int d = 0; d < 3; ++d)
        xyz.back().axis[d][size % lanes] = p[d];
    ++size;
}

Point Tree::Block::point(std::size_t i) const
{
    const auto &row = xyz[i / lanes].axis;
    return {row[0][i % lanes], row[1][i % lanes], row[2][i % lanes]};
}

bool Tree::Block::test(const Point &center, float threshold, std::size_t *visits) const
{
    using Vector = vamp::FloatVector<>;
    const auto x = Vector::fill(center[0]), y = Vector::fill(center[1]), z = Vector::fill(center[2]);
    const auto radius = Vector::fill(threshold);
    const auto full = size / lanes;
    for (std::size_t i = 0; i < full; ++i)
    {
        if (visits)
            ++*visits;
        const auto &row = xyz[i].axis;
        const auto dx = x - Vector(row[0].data());
        const auto dy = y - Vector(row[1].data());
        const auto dz = z - Vector(row[2].data());
        if (((dx * dx + dy * dy) + dz * dz).test_any_less_equal(radius))
            return true;
    }
    // Visit only occupied lanes in the tail, even for an infinite squared radius.
    if (visits && size % lanes)
        ++*visits;
    for (std::size_t i = full * lanes; i < size; ++i)
        if (distance2(center, point(i)) <= threshold)
            return true;
    return false;
}

Tree::Tree(const Cloud &initial, float pr, float mr, Settings config, bool measured, bool keep_candidate_ids)
  : settings(config), point_radius(pr), max_radius(mr), instrument(measured),
    verify_candidates(measured && keep_candidate_ids)
{
    require(settings.block > 1 && settings.balance > .5 && settings.balance < 1 &&
                settings.threshold && settings.budget >= 0,
            "Invalid tree settings");
    Cloud scratch = initial;
    live_ids.reserve(initial.size());
    for (const auto &p : initial)
        require(live_ids.insert(p.id).second, "Duplicate initial ID");
    allocate(none);
    stack.reserve(64);
    build(0, scratch.begin(), scratch.end());
    if (selective())
        budget = static_cast<std::size_t>(settings.budget * memory().used);
    if (settings.policy == Policy::eager)
    {
        budget = settings.eager_limit;
        fill_eager(0, Box::all());
    }
}

Tree::Partition Tree::partition(Iterator first, Iterator last, const Box &hull, bool approximate)
{
    const auto size = last - first;
    const auto median = size / 2;
    std::array<int, 3> axes{0, 1, 2};
    std::stable_sort(axes.begin(), axes.end(), [&](int a, int b) {
        return double(hull.hi[a]) - hull.lo[a] > double(hull.hi[b]) - hull.lo[b];
    });

    if (approximate && size >= 1024 && settings.split != SplitRule::exact)
    {
        int axis = axes.front();
        float value = 0;
        std::size_t best_band = 64, best_balance = 64;
        for (int d : axes)
        {
            std::array<float, 63> sample;
            for (std::size_t i = 0; i < sample.size(); ++i)
                sample[i] = (first + ((2 * i + 1) * size / (2 * sample.size())))->xyz[d];
            std::sort(sample.begin(), sample.end());
            if (settings.split == SplitRule::sample)
            {
                value = sample[31];
                best_band = 0;
                break;
            }
            for (auto q : {25, 31, 37})
            {
                const auto split = sample[q];
                const auto left = std::lower_bound(sample.begin(), sample.end(), split) - sample.begin();
                if (left < 19 || left > 44)
                    continue;
                const auto band = static_cast<std::size_t>(std::count_if(sample.begin(), sample.end(), [&](float v) {
                    return std::abs(double(v) - split) <= max_radius + point_radius;
                }));
                const auto balance = static_cast<std::size_t>(std::abs(2 * left - 63));
                if (std::tie(band, balance) < std::tie(best_band, best_balance))
                {
                    best_band = band;
                    best_balance = balance;
                    value = split;
                    axis = d;
                }
            }
        }
        if (best_band < 64)
        {
            const auto middle = std::partition(first, last, [&](const Record &p) { return p.xyz[axis] < value; });
            if (10 * (middle - first) >= 3 * size && 10 * (last - middle) >= 3 * size)
                return {axis, value, middle};
        }
        if (instrument)
            ++counters.median_fallbacks;
    }

    for (int axis : axes)
    {
        if (hull.lo[axis] == hull.hi[axis])
            continue;
        auto coord = [axis](const Record &p) { return p.xyz[axis]; };
        std::nth_element(first, first + median, last, [&](const Record &a, const Record &b) {
            return coord(a) < coord(b);
        });
        auto value = coord(*(first + median));
        auto lower = std::partition(first, last, [&](const Record &p) { return coord(p) < value; });
        auto upper = std::partition(lower, last, [&](const Record &p) { return coord(p) == value; });
        if (upper != last && (lower == first || upper - (first + median) < first + median - lower))
        {
            value = coord(*std::min_element(upper, last, [&](const Record &a, const Record &b) {
                return coord(a) < coord(b);
            }));
            return {axis, value, upper};
        }
        return {axis, value, lower};
    }
    return {0, 0, last};
}

Tree::Index Tree::allocate(Index parent)
{
    Index ix = pool.size();
    if (free_nodes.empty())
        pool.emplace_back();
    else
    {
        ix = free_nodes.back();
        free_nodes.pop_back();
    }
    pool[ix].parent = parent;
    return ix;
}

void Tree::build(Index ix, Iterator first, Iterator last, const Partition *chosen)
{
    auto &node = pool[ix];
    node.size = last - first;
    node.generation = ++generation;
    for (auto p = first; p != last; ++p)
        node.hull.include(p->xyz);
    if (node.size > block_target())
    {
        const auto part = chosen ? *chosen : partition(first, last, node.hull, true);
        if (part.middle != last)
        {
            node.axis = part.axis;
            node.split = part.split;
            const auto left = allocate(ix), right = allocate(ix);
            pool[ix].left = left;
            pool[ix].right = right;
            build(left, first, part.middle);
            build(right, part.middle, last);
            refresh(ix);
            return;
        }
    }
    auto &block = *(node.block = std::make_unique<Block>());
    block.reserve(node.size ? std::max(block_target(), node.size) : 0, true);
    for (auto p = first; p != last; ++p)
    {
        block.push(p->xyz);
        block.ids.push_back(p->id);
    }
}

void Tree::clear(Index ix)
{
    if (!pool[ix].leaf())
    {
        release(pool[ix].left);
        release(pool[ix].right);
    }
    drop(ix, false);
    const auto parent = pool[ix].parent;
    pool[ix] = Node{};
    pool[ix].parent = parent;
    if (settings.policy == Policy::adaptive)
        history.erase(ix);
}

void Tree::release(Index ix)
{
    clear(ix);
    free_nodes.push_back(ix);
}

void Tree::refresh(Index ix)
{
    auto &node = pool[ix];
    const auto &left = pool[node.left], &right = pool[node.right];
    node.hull = left.hull;
    node.hull.include(right.hull);
    node.size = left.size + right.size;
    node.leaves = left.leaves + right.leaves;
    node.valid = left.valid + right.valid;
}

void Tree::gather(Index ix, Cloud &out) const
{
    const auto &node = pool[ix];
    if (node.leaf())
    {
        for (std::size_t i = 0; i < node.size; ++i)
            out.push_back(node.block->record(i));
        return;
    }
    gather(node.left, out);
    gather(node.right, out);
}

Box Tree::child_cell(Box cell, const Node &node, bool right)
{
    (right ? cell.lo : cell.hi)[node.axis] = node.split;
    return cell;
}

Tree::Index Tree::locate(const Point &p, Box *cell) const
{
    Index ix = 0;
    while (!pool[ix].leaf())
    {
        const auto &node = pool[ix];
        const bool right = p[node.axis] >= node.split;
        if (cell)
            *cell = child_cell(*cell, node, right);
        ix = right ? node.right : node.left;
    }
    return ix;
}

void Tree::trim(Index ix)
{
    auto &node = pool[ix];
    if (node.changed != frame || node.leaf())
        return;
    trim(node.left);
    trim(node.right);
    refresh(ix);
    const auto left = node.left, right = node.right;
    if (!pool[left].size || !pool[right].size)
    {
        const auto remove = pool[left].size ? right : left;
        const auto keep = remove == left ? right : left;
        if (settings.policy != Policy::off)
            invalidate_subtree(keep);
        release(remove);
        const auto parent = node.parent;
        node = std::move(pool[keep]);
        node.parent = parent;
        node.changed = frame;
        node.visits = node.visits_frame = node.blocked_frame = 0;
        pool[keep] = Node{};
        free_nodes.push_back(keep);
        if (!node.leaf())
        {
            pool[node.left].parent = ix;
            pool[node.right].parent = ix;
        }
    }
    else if (pool[left].leaf() && pool[right].leaf() && node.size <= block_target() / 2)
    {
        Cloud pts;
        pts.reserve(node.size);
        gather(ix, pts);
        clear(ix);
        build(ix, pts.begin(), pts.end());
        pool[ix].changed = frame;
        if (instrument)
            ++counters.merges;
    }
}

void Tree::rebalance(Index ix)
{
    const auto &node = pool[ix];
    if (node.changed != frame || node.leaf())
        return;
    if (node.size >= 4 * block_target())
    {
        const auto heavy = std::max(pool[node.left].size, pool[node.right].size);
        if (heavy > settings.balance * node.size)
        {
            Cloud pts;
            pts.reserve(node.size);
            gather(ix, pts);
            const auto part = partition(pts.begin(), pts.end(), node.hull, true);
            const auto left = static_cast<std::size_t>(part.middle - pts.begin());
            if (instrument)
                counters.temporary_bytes = std::max(counters.temporary_bytes, pts.capacity() * sizeof(Record));
            if (std::max(left, pts.size() - left) < heavy)
            {
                if (instrument)
                {
                    ++counters.rebuilds;
                    counters.root_rebuilds += ix == 0;
                    counters.rebuilt_points += pts.size();
                }
                clear(ix);
                build(ix, pts.begin(), pts.end(), &part);
                return;
            }
        }
    }
    const auto left = node.left, right = node.right;
    rebalance(left);
    rebalance(right);
    refresh(ix);
}

void Tree::apply(const Delta &delta)
{
    ++frame;
    if (record_invalidated_cells)
        invalidated_cells.clear();
    if (delta.erase.empty() && delta.insert.empty())
        return;

    struct Edits { std::unordered_map<Id, Point> erase; Cloud insert; };
    std::unordered_map<Index, Edits> edits;
    std::unordered_set<Id> erased, inserted;
    for (const auto &p : delta.erase)
    {
        auto &group = edits[locate(p.xyz)];
        require(erased.insert(p.id).second, "Repeated deletion");
        group.erase.emplace(p.id, p.xyz);
    }
    for (const auto &p : delta.insert)
    {
        require(inserted.insert(p.id).second && (!live_ids.count(p.id) || erased.count(p.id)),
                "Repeated insertion");
        edits[locate(p.xyz)].insert.push_back(p);
    }
    for (const auto &[ix, group] : edits)
    {
        const auto &block = *pool[ix].block;
        std::size_t found = 0;
        for (std::size_t j = 0; j < block.size; ++j)
        {
            const auto it = group.erase.find(block.ids[j]);
            if (it != group.erase.end())
            {
                require(block.point(j) == it->second, "Incorrect old coordinates for deletion");
                ++found;
            }
        }
        require(found == group.erase.size(), "Deletion ID absent at old position");
    }

    if (instrument)
    {
        counters.routes += delta.erase.size() + delta.insert.size();
        counters.touched += edits.size();
    }
    if (pool[0].valid)
    {
        const auto start = instrument ? Clock::now() : Clock::time_point{};
        for (const auto *changes : {&delta.erase, &delta.insert})
            for (const auto &p : *changes)
                invalidate(0, Box::all(), p.xyz);
        if (instrument)
            counters.drop_ns += elapsed(start);
    }
    for (auto id : erased)
        live_ids.erase(id);
    live_ids.insert(inserted.begin(), inserted.end());

    for (const auto &[ix, group] : edits)
    {
        const auto &node = pool[ix];
        Cloud pts;
        pts.reserve(node.size - group.erase.size() + group.insert.size());
        for (std::size_t j = 0; j < node.size; ++j)
        {
            const auto record = node.block->record(j);
            if (!group.erase.count(record.id))
                pts.push_back(record);
        }
        pts.insert(pts.end(), group.insert.begin(), group.insert.end());
        if (instrument)
        {
            counters.scanned += node.size;
            counters.temporary_bytes = std::max(counters.temporary_bytes, pts.capacity() * sizeof(Record));
        }
        if (pts.size() <= block_target())
        {
            auto &leaf = pool[ix];
            auto &block = *leaf.block;
            block.xyz.clear();
            block.ids.clear();
            block.size = 0;
            block.reserve(pts.size() ? block_target() : 0, true);
            leaf.size = pts.size();
            leaf.hull = Box{};
            for (const auto &p : pts)
            {
                block.push(p.xyz);
                block.ids.push_back(p.id);
                leaf.hull.include(p.xyz);
            }
            for (auto n = ix; n != none && pool[n].changed != frame; n = pool[n].parent)
                pool[n].changed = frame;
            continue;
        }
        // Keep the cell's state if it remains a leaf. Any cached list that included
        // an edit was already dropped against the old topology.
        auto saved = std::move(pool[ix].cache);
        const auto visits_frame = node.visits_frame, blocked = node.blocked_frame;
        const auto previous_generation = node.generation;
        const auto visits = node.visits;
        const auto parent = node.parent;
        pool[ix] = Node{};
        pool[ix].parent = parent;
        build(ix, pts.begin(), pts.end());
        if (pool[ix].leaf())
        {
            pool[ix].cache = std::move(saved);
            pool[ix].valid = pool[ix].cache ? 1 : 0;
            pool[ix].visits_frame = visits_frame;
            pool[ix].blocked_frame = blocked;
            pool[ix].generation = previous_generation;
            pool[ix].visits = visits;
        }
        else
        {
            require(!saved, "Edited leaf retained an affected cache entry");
            if (settings.policy == Policy::adaptive)
                history.erase(ix);
            if (instrument)
                ++counters.splits;
        }
        for (auto n = ix; n != none && pool[n].changed != frame; n = pool[n].parent)
            pool[n].changed = frame;
    }
    trim(0);
    rebalance(0);
    if (settings.policy == Policy::eager)
        fill_eager(0, Box::all());
}

double Tree::candidate_threshold() const
{
    const auto threshold = double(squared(max_radius + point_radius));
    // Account for rounding in the float point predicate. The float query itself
    // remains the final test, so this margin can only retain extra candidates.
    return threshold * (1. + 16 * std::numeric_limits<float>::epsilon()) +
        16 * double(std::numeric_limits<float>::denorm_min());
}

void Tree::invalidate(Index ix, const Box &cell, const Point &p)
{
    const auto &node = pool[ix];
    if (!node.valid || cell.separation2({p, p}) > candidate_threshold())
        return;
    if (node.leaf())
    {
        drop(ix, false);
        return;
    }
    invalidate(node.left, child_cell(cell, node, false), p);
    invalidate(node.right, child_cell(cell, node, true), p);
}

void Tree::invalidate_subtree(Index ix)
{
    auto &node = pool[ix];
    if (!node.leaf())
    {
        invalidate_subtree(node.left);
        invalidate_subtree(node.right);
    }
    drop(ix, false);
    node.visits_frame = node.blocked_frame = 0;
    node.generation = ++generation;
    node.visits = 0;
    if (settings.policy == Policy::adaptive)
        history.erase(ix);
}

void Tree::drop(Index ix, bool eviction)
{
    auto &node = pool[ix];
    if (!node.cache)
        return;
    const auto profile_start = calibration ? Clock::now() : Clock::time_point{};
    const auto category = calibration ? group(ix, node.cache->block.size) : 0;
    if (instrument)
    {
        ++(eviction ? counters.evicted : counters.invalidated);
        counters.retired_hits += node.cache->hits;
        if (record_list_events)
            list_events.push_back({eviction ? 2u : 1u, node.cache->block.size, node.cache->hits, 0});
        if (record_invalidated_cells && !eviction)
        {
            auto cell = Box::all();
            for (auto child = ix, ancestor = node.parent; ancestor != none;
                 child = ancestor, ancestor = pool[ancestor].parent)
            {
                const auto &parent = pool[ancestor];
                const auto axis = parent.axis;
                if (parent.right == child)
                    cell.lo[axis] = std::max(cell.lo[axis], parent.split);
                else
                    cell.hi[axis] = std::min(cell.hi[axis], parent.split);
            }
            invalidated_cells.push_back(cell);
        }
    }
    cache_bytes -= sizeof(Cache) + node.cache->block.xyz.capacity() * sizeof(Coordinates);
    if (selective())
    {
        cache_bytes -= lru_entry_bytes;
        lru.erase(node.cache->lru);
    }
    if (settings.policy == Policy::adaptive && !eviction)
    {
        auto &h = history[ix];
        if (h.arrivals)
        {
            h.prediction = h.observed ? (h.prediction + h.arrivals + 1) / 2 : h.arrivals;
            h.observed = true;
        }
        h.arrivals = 0;
    }
    node.cache.reset();
    if (eviction)
        node.blocked_frame = frame;
    for (auto n = ix; n != none; n = pool[n].parent)
        --pool[n].valid;
    if (calibration)
    {
        auto &values = (*calibration)[category];
        ++values.retired;
        values.drop_ns += elapsed(profile_start);
    }
}

bool Tree::candidates(Index ix, const Box &cell, Block &out, std::size_t limit) const
{
    const auto &node = pool[ix];
    if (!node.size || cell.separation2(node.hull) > candidate_threshold())
        return true;
    if (!node.leaf())
        return candidates(node.left, cell, out, limit) && candidates(node.right, cell, out, limit);
    for (std::size_t j = 0; j < node.size; ++j)
    {
        const auto p = node.block->point(j);
        if (cell.separation2({p, p}) <= candidate_threshold())
        {
            if (out.size == limit)
                return false;
            if (out.size % lanes == 0 && out.xyz.size() == out.xyz.capacity())
                out.xyz.reserve(std::min(limit / lanes, std::max<std::size_t>(1, out.xyz.size() * 2)));
            out.push(p);
            if (verify_candidates)
                out.ids.push_back(node.block->ids[j]);
        }
    }
    return true;
}

void Tree::materialize(Index ix, const Box &cell, bool eager)
{
    const auto start = (instrument || calibration) ? Clock::now() : Clock::time_point{};
    auto cache = std::make_unique<Cache>();
    const auto overhead = estimated_list_bytes(cache->block);
    const auto available = eager ? budget - cache_bytes : budget;
    const auto limit = available > overhead
        ? (available - overhead) / sizeof(Coordinates) * lanes : 0;
    const auto complete = candidates(0, cell, cache->block, limit);
    if (settings.policy == Policy::adaptive && complete)
    {
        auto &h = history[ix];
        h.candidates = cache->block.size;
        h.size_known = true;
    }
    const auto bytes = estimated_list_bytes(cache->block);
    if (!complete || bytes > available)
    {
        if (eager)
            throw EagerLimit("Eager lists exceed the configured memory limit");
        pool[ix].blocked_frame = frame;
        if (instrument)
        {
            ++counters.aborted;
            const auto time = elapsed(start);
            counters.build_ns += time;
            if (record_list_events)
                list_events.push_back({3, cache->block.size, 0, time});
        }
        return;
    }
    // Diagnostic candidate IDs do not change eviction and admission decisions.
    if (!eager)
    {
        while (cache_bytes + bytes > budget)
            drop(lru.back(), true);
        lru.push_front(ix);
        cache->lru = lru.begin();
    }
    cache_bytes += bytes;
    cache->generation = pool[ix].generation;
    pool[ix].cache = std::move(cache);
    for (auto n = ix; n != none; n = pool[n].parent)
        ++pool[n].valid;
    if (calibration)
    {
        auto &values = (*calibration)[group(ix, pool[ix].cache->block.size)];
        ++values.builds;
        values.build_ns += elapsed(start);
    }
    if (instrument)
    {
        ++counters.built;
        const auto count = pool[ix].cache->block.size;
        counters.candidates += count;
        const auto time = elapsed(start);
        counters.build_ns += time;
        if (record_list_events)
            list_events.push_back({0, count, 0, time});
    }
}

void Tree::fill_eager(Index ix, const Box &cell)
{
    const auto &node = pool[ix];
    if (node.valid == node.leaves)
        return;
    if (node.leaf())
    {
        materialize(ix, cell, true);
        return;
    }
    fill_eager(node.left, child_cell(cell, node, false));
    fill_eager(node.right, child_cell(cell, node, true));
}

void Tree::set_max_radius(float radius)
{
    if (radius == max_radius)
        return;
    invalidate_subtree(0);
    max_radius = radius;
    if (settings.policy == Policy::eager)
        fill_eager(0, Box::all());
}

bool Tree::query(const Sphere &sphere, float threshold)
{
    stack.clear();
    stack.push_back(0);
    while (!stack.empty())
    {
        const auto ix = stack.back();
        stack.pop_back();
        const auto &node = pool[ix];
        if (instrument)
            ++counters.nodes;
        if (!node.size || node.hull.distance2(sphere.center) > threshold)
            continue;
        if (node.leaf())
        {
            if (node.block->test(sphere.center, threshold, instrument ? &counters.blocks : nullptr))
                return true;
        }
        else
        {
            const bool right = sphere.center[node.axis] >= node.split;
            stack.push_back(right ? node.left : node.right);
            stack.push_back(right ? node.right : node.left);
        }
    }
    return false;
}

bool Tree::collides(const Sphere &sphere)
{
    const auto threshold = squared(sphere.radius + point_radius);
    if (settings.policy == Policy::off || sphere.radius > max_radius)
        return query(sphere, threshold);
    if (record_invalidated_cells)
        counters.invalidated_queries += std::any_of(invalidated_cells.begin(), invalidated_cells.end(),
            [&](const Box &cell) {
                for (int d = 0; d < 3; ++d)
                    if (sphere.center[d] < cell.lo[d] || sphere.center[d] >= cell.hi[d])
                        return false;
                return true;
            });
    if (!pool[0].size || pool[0].hull.distance2(sphere.center) > threshold)
        return false;
    auto cell = Box::all();
    const auto ix = locate(sphere.center, &cell);
    auto &node = pool[ix];
    if (settings.policy == Policy::adaptive)
        ++history[ix].arrivals;
    if (node.cache)
    {
        if (selective())
            lru.splice(lru.begin(), lru, node.cache->lru);
        if (instrument)
        {
            ++node.cache->hits;
            ++counters.hits;
        }
        return node.cache->block.test(sphere.center, threshold,
                                      instrument ? &counters.candidate_blocks : nullptr);
    }
    if (instrument)
        ++counters.misses;
    const auto hit = query(sphere, threshold);
    if (selective() && node.blocked_frame != frame)
    {
        if (node.visits_frame != frame)
        {
            node.visits_frame = frame;
            node.visits = 0;
        }
        ++node.visits;
        if (ready(ix))
            materialize(ix, cell, false);
    }
    return hit;
}

bool Tree::selective() const
{
    return settings.policy == Policy::lazy || settings.policy == Policy::adaptive;
}

std::size_t Tree::estimated_list_bytes(const Block &block) const
{
    return sizeof(Cache) + block.xyz.capacity() * sizeof(Coordinates) +
        (selective() ? lru_entry_bytes : 0);
}

std::size_t Tree::group(Index ix, std::size_t count) const
{
    const auto occupancy = pool[ix].size <= block_target() / 2 ? 0 : 3;
    return occupancy + (count <= 2 * block_target() ? 0 : count <= 8 * block_target() ? 1 : 2);
}

bool Tree::ready(Index ix)
{
    const auto visits = pool[ix].visits;
    if (settings.policy == Policy::lazy)
        return visits >= settings.threshold;
    const auto &h = history.at(ix);
    if (!h.observed || !h.size_known)
        return visits >= settings.threshold;
    const auto needed = settings.minimum_hits[group(ix, h.candidates)];
    if (needed < 0)
        return visits >= settings.threshold;
    return needed > 0 && h.prediction > h.arrivals &&
        h.prediction - h.arrivals >= static_cast<std::size_t>(needed);
}

void Tree::profile_query(const Sphere &sphere, std::array<PilotGroup, 6> &pilot)
{
    require(settings.policy == Policy::eager, "List calibration requires eager materialization");
    const auto threshold = squared(sphere.radius + point_radius);
    if (!pool[0].size || pool[0].hull.distance2(sphere.center) > threshold)
        return;
    const auto ix = locate(sphere.center);
    const auto &cache = pool[ix].cache;
    require(bool(cache), "Missing eager list during calibration");
    auto &values = pilot[group(ix, cache->block.size)];
    const auto time_a = [&] {
        const auto start = Clock::now();
        const auto hit = query(sphere, threshold);
        values.ordinary_ns += elapsed(start);
        return hit;
    };
    const auto time_b = [&] {
        const auto start = Clock::now();
        const auto hit = collides(sphere);
        values.hit_ns += elapsed(start);
        return hit;
    };
    bool a, b;
    if (values.samples++ % 2)
    {
        a = time_a();
        b = time_b();
    }
    else
    {
        b = time_b();
        a = time_a();
    }
    require(a == b, "List calibration changed a collision answer");
}

Memory Tree::memory() const
{
    Memory m;
    const auto registry = live_ids.size() * (sizeof(Id) + sizeof(void *)) +
                          live_ids.bucket_count() * sizeof(void *);
    const auto adaptive = settings.policy == Policy::adaptive
        ? history.size() * (sizeof(Index) + sizeof(History) + sizeof(void *)) +
            history.bucket_count() * sizeof(void *) : 0;
    m.nodes = (pool.size() - free_nodes.size()) * sizeof(Node);
    m.used = sizeof(Tree) + m.nodes + registry + adaptive + free_nodes.size() * sizeof(Index);
    m.reserved = sizeof(Tree) + pool.capacity() * sizeof(Node) + registry + adaptive +
        (free_nodes.capacity() + stack.capacity()) * sizeof(Index);
    m.free_nodes = free_nodes.size();
    std::vector<std::pair<Index, std::size_t>> pending{{0, 1}};
    while (!pending.empty())
    {
        const auto [ix, depth] = pending.back();
        pending.pop_back();
        const auto &node = pool[ix];
        m.depth = std::max(m.depth, depth);
        if (!node.leaf())
        {
            pending.emplace_back(node.left, depth + 1);
            pending.emplace_back(node.right, depth + 1);
            continue;
        }
        ++m.leaves;
        const auto &block = *node.block;
        m.leaf_capacity += block.xyz.capacity() * lanes;
        m.free_blocks += block.xyz.capacity() - block.xyz.size();
        m.coordinates += block.size * sizeof(Point);
        m.ids += block.size * sizeof(Id);
        m.used += sizeof(Block) + block.size * (sizeof(Point) + sizeof(Id));
        m.reserved += sizeof(Block) + block.bytes();
        if (node.cache)
        {
            ++m.list_cells;
            const auto &list = node.cache->block;
            m.list_points += list.size;
            m.used += sizeof(Cache) + list.size * sizeof(Point) +
                (selective() ? lru_entry_bytes : 0);
        }
    }
    m.lists = cache_bytes;
    m.reserved += cache_bytes;
    return m;
}

std::uint64_t Tree::topology() const
{
    std::uint64_t hash = 14695981039346656037ull;
    std::vector<Index> pending{0};
    while (!pending.empty())
    {
        const auto &node = pool[pending.back()];
        pending.pop_back();
        hash = (hash ^ node.size) * 1099511628211ull;
        if (!node.leaf())
        {
            hash = (hash ^ node.axis) * 1099511628211ull;
            hash = (hash ^ std::hash<float>{}(node.split)) * 1099511628211ull;
            pending.push_back(node.right);
            pending.push_back(node.left);
        }
    }
    return hash;
}

void Tree::verify(const Cloud &expected) const
{
    Cloud actual;
    gather(0, actual);
    auto sorted = expected;
    auto by_id = [](const Record &a, const Record &b) { return a.id < b.id; };
    std::sort(actual.begin(), actual.end(), by_id);
    std::sort(sorted.begin(), sorted.end(), by_id);
    require(actual == sorted && live_ids.size() == sorted.size(), "Incorrect owner multiset");
    const auto check = [&](auto &&self, Index ix, Index parent, const Box &cell) -> void {
        const auto &node = pool[ix];
        require(node.parent == parent, "Incorrect parent");
        Box hull;
        if (node.leaf())
        {
            require(node.block->size == node.size && node.valid == bool(node.cache), "Incorrect leaf counts");
            for (std::size_t j = 0; j < node.size; ++j)
            {
                const auto p = node.block->record(j);
                require(locate(p.xyz) == ix && live_ids.count(p.id), "Incorrect owner route");
                hull.include(p.xyz);
            }
            if (node.cache)
                require(node.generation == node.cache->generation, "Stale cache generation");
            if (node.cache && verify_candidates)
            {
                std::vector<Id> ids;
                for (const auto &p : actual)
                    if (cell.separation2({p.xyz, p.xyz}) <= candidate_threshold())
                        ids.push_back(p.id);
                auto stored = node.cache->block.ids;
                std::sort(stored.begin(), stored.end());
                require(ids == stored, "Incorrect candidate IDs");
                for (std::size_t j = 0; j < stored.size(); ++j)
                {
                    auto id = node.cache->block.ids[j];
                    auto it = std::lower_bound(actual.begin(), actual.end(), Id(id),
                                              [](const Record &p, Id i) { return p.id < i; });
                    require(node.cache->block.point(j) == it->xyz, "Incorrect candidate coordinates");
                }
            }
        }
        else
        {
            self(self, node.left, ix, child_cell(cell, node, false));
            self(self, node.right, ix, child_cell(cell, node, true));
            const auto &a = pool[node.left], &b = pool[node.right];
            hull = a.hull;
            hull.include(b.hull);
            require(node.size == a.size + b.size && node.valid == a.valid + b.valid &&
                        node.leaves == a.leaves + b.leaves, "Incorrect subtree counts");
        }
        require(hull.lo == node.hull.lo && hull.hi == node.hull.hi, "Incorrect hull");
    };
    check(check, 0, none, Box::all());
}
}
