#pragma once

#include <array>
#include <cstdint>
#include <span>
#include <utility>

#include "core/types.hpp"

namespace mpb::planning {

std::array<Sphere, kRobotSpheres> robotSpheres(
    const Configuration& configuration);
std::span<const std::pair<std::uint32_t, std::uint32_t>> selfCollisionPairs();
bool withinBounds(const Configuration& configuration);

double configurationDistance(const Configuration& first,
                             const Configuration& second);
Configuration interpolate(const Configuration& first,
                          const Configuration& second, double fraction);

}  // namespace mpb::planning
