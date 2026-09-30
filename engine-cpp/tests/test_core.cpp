#include "pathcraft_core.hpp"

#include <cassert>
#include <cmath>
#include <cstring>
#include <iostream>
#include <string>
#include <vector>

static void test_uniform_optimality_all_algos() {
    const int w = 32;
    const int h = 32;
    auto grid = pathcraft::generate_map(w, h, "open_obstacles", 42, 0.22);
    const pathcraft::Point s{1, 1};
    const pathcraft::Point g{w - 2, h - 2};

    const auto dijk = pathcraft::solve_grid(grid.data(), w, h, s, g, "dijkstra", "octile", true, 1.0, false);
    const auto astar = pathcraft::solve_grid(grid.data(), w, h, s, g, "astar", "octile", true, 1.0, false);
    const auto bidir = pathcraft::solve_grid(grid.data(), w, h, s, g, "bidir_astar", "octile", true, 1.0, false);
    const auto jps = pathcraft::solve_grid(grid.data(), w, h, s, g, "jps", "octile", true, 1.0, false);
    const auto gbfs = pathcraft::solve_grid(grid.data(), w, h, s, g, "gbfs", "octile", true, 1.0, false);
    const auto theta = pathcraft::solve_grid(grid.data(), w, h, s, g, "theta_star", "euclidean", true, 1.0, false);
    const auto ida = pathcraft::solve_grid(grid.data(), w, h, s, g, "ida_star", "octile", true, 1.0, false);
    const auto ara = pathcraft::solve_grid(grid.data(), w, h, s, g, "ara_star", "octile", true, 2.5, false);

    assert(dijk.found && astar.found && bidir.found && jps.found);
    assert(gbfs.found && theta.found && ara.found);

    assert(std::abs(astar.cost - dijk.cost) < 1e-5);
    assert(std::abs(bidir.cost - dijk.cost) < 1e-5);
    assert(std::abs(jps.cost - dijk.cost) < 1e-5);
    assert(std::abs(ara.cost - dijk.cost) < 1e-5);
    assert(theta.cost <= dijk.cost + 1e-5);
    if (!ida.capped) {
        assert(ida.found && std::abs(ida.cost - dijk.cost) < 1e-5);
    }

    assert(!ara.anytime_steps.empty());
    for (std::size_t i = 1; i < ara.anytime_steps.size(); ++i) {
        assert(ara.anytime_steps[i].cost <= ara.anytime_steps[i - 1].cost + 1e-5);
    }
}

static void test_weighted_terrain_parity() {
    const int w = 48;
    const int h = 48;
    auto grid = pathcraft::generate_map(w, h, "terrain", 7, 0.25);
    const pathcraft::Point s{1, 1};
    const pathcraft::Point g{w - 2, h - 2};

    const auto dijk = pathcraft::solve_grid(grid.data(), w, h, s, g, "dijkstra", "octile", true, 1.0, false);
    const auto astar = pathcraft::solve_grid(grid.data(), w, h, s, g, "astar", "octile", true, 1.0, false);
    const auto bidir = pathcraft::solve_grid(grid.data(), w, h, s, g, "bidir_astar", "octile", true, 1.0, false);

    assert(dijk.found && astar.found && bidir.found);
    assert(std::abs(astar.cost - dijk.cost) < 1e-5);
    assert(std::abs(bidir.cost - dijk.cost) < 1e-5);
}

static void test_jps_expansions_and_theta_shortcut() {
    const int w = 64;
    const int h = 64;
    std::vector<std::uint8_t> open_grid(static_cast<std::size_t>(w * h), 1);
    for (int y = 20; y < 44; ++y) {
        open_grid[y * w + 32] = 0;
    }
    const pathcraft::Point s{2, 2};
    const pathcraft::Point g{60, 58};

    const auto astar = pathcraft::solve_grid(open_grid.data(), w, h, s, g, "astar", "octile", true, 1.0, false);
    const auto jps = pathcraft::solve_grid(open_grid.data(), w, h, s, g, "jps", "octile", true, 1.0, false);
    const auto theta = pathcraft::solve_grid(open_grid.data(), w, h, s, g, "theta_star", "euclidean", true, 1.0, false);

    assert(astar.found && jps.found && theta.found);
    assert(std::abs(jps.cost - astar.cost) < 1e-5);
    assert(jps.expanded < astar.expanded);
    assert(theta.cost < astar.cost - 0.5);
    for (const auto& p : theta.path) {
        assert(open_grid[p.y * w + p.x] > 0);
    }
}

static void test_mapf_warehouse_collision_free() {
    const int w = 24;
    const int h = 24;
    auto grid = pathcraft::generate_map(w, h, "warehouse", 11, 0.2);

    std::vector<pathcraft::Point> starts = {
        {1, 3}, {1, 8}, {1, 13}, {22, 3}, {22, 8}, {22, 13}
    };
    std::vector<pathcraft::Point> goals = {
        {22, 13}, {22, 8}, {22, 3}, {1, 13}, {1, 8}, {1, 3}
    };
    for (const auto& p : starts) grid[p.y * w + p.x] = 1;
    for (const auto& p : goals) grid[p.y * w + p.x] = 1;

    const auto res = pathcraft::solve_mapf(grid.data(), w, h, starts, goals, 120);
    assert(res.solved);
    assert(res.collision_free);
    assert(res.trajectories.size() == starts.size());
    assert(res.makespan > 0 && res.sum_of_costs >= res.makespan);
}

static void test_c_abi_roundtrip() {
    assert(std::strcmp(pc_core_version(), "0.1.0") == 0);
    const int w = 16;
    const int h = 16;
    std::vector<std::uint8_t> grid(static_cast<std::size_t>(w * h), 1);
    assert(pc_generate_map(w, h, "open_obstacles", 5, 0.15, grid.data()) == 0);

    char* solve_json = pc_solve_grid_json(grid.data(), w, h, 1, 1, 14, 14, "astar", "octile", 1, 1.0, 1);
    assert(solve_json != nullptr);
    const std::string s(solve_json);
    pc_free_string(solve_json);
    assert(s.find("\"found\":true") != std::string::npos);

    const int starts[4] = {1, 1, 14, 1};
    const int goals[4] = {14, 1, 1, 1};
    char* mapf_json = pc_solve_mapf_json(grid.data(), w, h, starts, goals, 2, 60);
    assert(mapf_json != nullptr);
    const std::string ms(mapf_json);
    pc_free_string(mapf_json);
    assert(ms.find("\"collision_free\":true") != std::string::npos);
}

int main() {
    test_uniform_optimality_all_algos();
    test_weighted_terrain_parity();
    test_jps_expansions_and_theta_shortcut();
    test_mapf_warehouse_collision_free();
    test_c_abi_roundtrip();
    std::cout << "pathcraft_core tests passed (5/5)\n";
    return 0;
}
