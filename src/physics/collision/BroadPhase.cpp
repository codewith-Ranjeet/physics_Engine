#include "physics2d/Physics.hpp"

#include <algorithm>
#include <vector>

namespace physics2d {
std::vector<AabbPair> bruteForceAabbPairs(const std::vector<AABB>& bounds) {
    std::vector<AabbPair> pairs;
    for (std::size_t i = 0; i < bounds.size(); ++i)
        for (std::size_t j = i + 1; j < bounds.size(); ++j)
            if (bounds[i].overlaps(bounds[j])) pairs.emplace_back(i, j);
    return pairs;
}

std::vector<AabbPair> sweepAndPruneAabbPairs(const std::vector<AABB>& bounds) {
    std::vector<std::size_t> order(bounds.size());
    for (std::size_t i = 0; i < order.size(); ++i) order[i] = i;
    std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
        if (bounds[a].min.x == bounds[b].min.x) return a < b;
        return bounds[a].min.x < bounds[b].min.x;
    });
    std::vector<AabbPair> pairs;
    for (std::size_t i = 0; i < order.size(); ++i) {
        for (std::size_t j = i + 1; j < order.size(); ++j) {
            if (bounds[order[j]].min.x > bounds[order[i]].max.x) break;
            if (bounds[order[i]].overlaps(bounds[order[j]]))
                pairs.emplace_back(std::min(order[i], order[j]), std::max(order[i], order[j]));
        }
    }
    std::sort(pairs.begin(), pairs.end());
    return pairs;
}

} // namespace physics2d
