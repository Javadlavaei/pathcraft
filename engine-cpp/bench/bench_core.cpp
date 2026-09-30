#include "pathcraft_core.hpp"

#include <array>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

static void run_suite(const std::string& label, const std::string& kind, int size, std::uint32_t seed) {
    auto grid = pathcraft::generate_map(size, size, kind, seed, 0.22);
    const pathcraft::Point s{1, 1};
    const pathcraft::Point g{size - 2, size - 2};
    grid[s.y * size + s.x] = 1;
    grid[g.y * size + g.x] = 1;

    std::cout << "=== " << label << " (" << size << "x" << size << " " << kind << ") ===\n";
    std::cout << std::left << std::setw(14) << "algorithm"
              << std::right << std::setw(10) << "found"
              << std::setw(12) << "cost"
              << std::setw(12) << "expanded"
              << std::setw(14) << "elapsed_ms" << "\n";

    const std::vector<std::string> algos =
        (kind == "terrain")
            ? std::vector<std::string>{"dijkstra", "astar", "bidir_astar", "gbfs", "theta_star", "ara_star"}
            : std::vector<std::string>{"dijkstra", "astar", "bidir_astar", "jps", "theta_star", "gbfs", "ara_star"};

    for (const auto& algo : algos) {
        const std::string h = (algo == "theta_star") ? "euclidean" : "octile";
        const double w = (algo == "ara_star") ? 2.5 : 1.0;
        const auto res = pathcraft::solve_grid(grid.data(), size, size, s, g, algo, h, true, w, false);
        std::cout << std::left << std::setw(14) << algo
                  << std::right << std::setw(10) << (res.found ? "yes" : "no")
                  << std::setw(12) << std::fixed << std::setprecision(2) << res.cost
                  << std::setw(12) << res.expanded
                  << std::setw(14) << std::setprecision(3) << (res.elapsed_us / 1000.0) << "\n";
    }
}

int main() {
    run_suite("Uniform Obstacles", "open_obstacles", 256, 42);
    std::cout << "\n";
    run_suite("Weighted Terrain", "terrain", 256, 7);
    std::cout << "\n";

    const int w = 32;
    const int h = 32;
    auto grid = pathcraft::generate_map(w, h, "warehouse", 19, 0.2);
    std::vector<pathcraft::Point> starts = {
        {1, 3}, {1, 8}, {1, 13}, {1, 18}, {1, 23},
        {30, 3}, {30, 8}, {30, 13}, {30, 18}, {30, 23}
    };
    std::vector<pathcraft::Point> goals = {
        {30, 23}, {30, 18}, {30, 13}, {30, 8}, {30, 3},
        {1, 23}, {1, 18}, {1, 13}, {1, 8}, {1, 3}
    };
    for (const auto& p : starts) grid[p.y * w + p.x] = 1;
    for (const auto& p : goals) grid[p.y * w + p.x] = 1;

    const auto mapf = pathcraft::solve_mapf(grid.data(), w, h, starts, goals, 160);
    std::cout << "=== MAPF Warehouse (32x32, 10 agents) ===\n"
              << "solved=" << (mapf.solved ? "yes" : "no")
              << " collision_free=" << (mapf.collision_free ? "yes" : "no")
              << " makespan=" << mapf.makespan
              << " sum_of_costs=" << mapf.sum_of_costs
              << " elapsed_ms=" << std::fixed << std::setprecision(3) << (mapf.elapsed_us / 1000.0) << "\n";
    return 0;
}
