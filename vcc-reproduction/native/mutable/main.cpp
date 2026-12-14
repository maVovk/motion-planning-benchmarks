#include "experiments.hh"
#include <iostream>

int main(int argc, char **argv) try
{
    using namespace mutable_cloud;
    const std::string usage =
        "mutable_cloud test\n"
        "mutable_cloud export MANIFEST CONFIG DATA SHA [--controls]\n"
        "mutable_cloud check DATA [ROBOT[/MODE]]\n"
        "mutable_cloud run DATA OUT E0|E1|E2|E3|E4|all [--smoke] [--select ROBOT[/MODE]] [--method NAME]\n"
        "mutable_cloud rss DATA OUT ROBOT/MODE METHOD\n"
        "mutable_cloud adaptive DATA FIXED_RESULTS OUT\n"
        "mutable_cloud aggregate OUT";
    require(argc >= 2, usage);
    const std::string action = argv[1];
    if (action == "test" && argc == 2)
        check_small();
    else if (action == "export" && (argc == 6 || (argc == 7 && std::string(argv[6]) == "--controls")))
        export_workload(argv[2], argv[3], argv[4], argv[5], argc == 7);
    else if (action == "check" && (argc == 3 || argc == 4))
        check_workload(argv[2], argc == 4 ? argv[3] : "");
    else if (action == "adaptive" && argc == 5)
        run_adaptive(argv[2], argv[3], argv[4]);
    else if (action == "aggregate" && argc == 3)
        aggregate(argv[2]);
    else if (action == "rss" && argc == 6)
        run_experiments(argv[2], argv[3], {"E1", argv[4], argv[5], true, true});
    else if (action == "run" && argc >= 5)
    {
        ExperimentOptions options;
        options.series = argv[4];
        for (int i = 5; i < argc; ++i)
        {
            const std::string flag = argv[i];
            if (flag == "--smoke")
                options.smoke = true;
            else if (flag == "--select" && i + 1 < argc)
                options.selection = argv[++i];
            else if (flag == "--method" && i + 1 < argc)
                options.method = argv[++i];
            else
                throw std::runtime_error(usage);
        }
        run_experiments(argv[2], argv[3], options);
    }
    else
        throw std::runtime_error(usage);
}
catch (const std::exception &error)
{
    std::cerr << error.what() << '\n';
    return 1;
}
