#include "benchmarks/cli.hpp"

#include <charconv>
#include <stdexcept>
#include <string_view>

namespace mpb::planning {

CommandLineOptions parseCommandLine(int argc, char** argv) {
  CommandLineOptions options;
  if (argc == 2 && std::string_view(argv[1]) == "--describe") {
    options.describe = true;

    return options;
  }

  if (argc > 1 && std::string_view(argv[1]) == "--correctness") {
    options.correctness = true;
    --argc;
    ++argv;
  }

  if (argc < 5) {
    throw std::invalid_argument(
        "usage: planning_benchmark [--benchmark_* options] or "
        "[--correctness] {vamp|ompl} N scene_seed planner_seed "
        "[--scene scaling] [--export FILE | --profile REPETITIONS]");
  }

  options.planner = argv[1];
  const auto& planner = options.planner;
  options.obstacle_count = std::stoul(argv[2]);
  options.scene_seed = std::stoul(argv[3]);
  options.planner_seed = std::stoul(argv[4]);

  if (options.obstacle_count == 0) {
    throw std::invalid_argument("N must be positive");
  }
  if (planner != "vamp" && planner != "ompl") {
    throw std::invalid_argument("Unknown planner");
  }

  for (int i = 5; i < argc; i += 2) {
    if (i + 1 >= argc) {
      throw std::invalid_argument("Missing option value");
    }

    const std::string_view option(argv[i]);
    if (option == "--export") {
      options.export_file = argv[i + 1];
    } else if (option == "--scene") {
      if (std::string_view(argv[i + 1]) != "scaling") {
        throw std::invalid_argument("--scene must be 'scaling'");
      }
      options.scaling_scene = true;
    } else if (option == "--profile") {
      const std::string_view value(argv[i + 1]);
      const auto end = value.data() + value.size();
      const auto [ptr, error] =
          std::from_chars(value.data(), end, options.profile_repetitions);
      if (error != std::errc{} || ptr != end || options.profile_repetitions == 0) {
        throw std::invalid_argument("--profile requires a positive repetition count");
      }
    } else {
      throw std::invalid_argument("Unknown option");
    }
  }

  if (options.profile_repetitions &&
      (options.correctness || !options.export_file.empty())) {
    throw std::invalid_argument("--profile cannot be combined with --correctness or --export");
  }

  return options;
}

}  // namespace mpb::planning
