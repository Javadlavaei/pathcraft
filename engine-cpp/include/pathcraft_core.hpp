#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace pathcraft {

struct Point {
    int x;
    int y;
};

struct AnytimeStep {
    double epsilon;
    double cost;
    std::size_t expanded;
    double elapsed_us;
};

struct SolveResult {
    std::string algorithm;
    std::string heuristic;
    bool found = false;
    bool capped = false;
    double cost = 0.0;
    std::size_t expanded = 0;
    std::size_t generated = 0;
    double elapsed_us = 0.0;
    std::vector<Point> path;
    std::vector<Point> visited;
    std::vector<AnytimeStep> anytime_steps;
};

struct MapfResult {
    bool solved = false;
    int makespan = 0;
    int sum_of_costs = 0;
    double elapsed_us = 0.0;
    bool collision_free = false;
    std::vector<std::vector<Point>> trajectories;
};

std::vector<std::uint8_t> generate_map(
    int width,
    int height,
    const std::string& kind,
    std::uint32_t seed,
    double density
);

SolveResult solve_grid(
    const std::uint8_t* grid,
    int width,
    int height,
    Point start,
    Point goal,
    const std::string& algo,
    const std::string& heuristic,
    bool allow_diag,
    double weight,
    bool record_trace
);

MapfResult solve_mapf(
    const std::uint8_t* grid,
    int width,
    int height,
    const std::vector<Point>& starts,
    const std::vector<Point>& goals,
    int max_time
);

}

extern "C" {

const char* pc_core_version(void);
void pc_free_string(char* ptr);

int pc_generate_map(
    int width,
    int height,
    const char* kind,
    uint32_t seed,
    double density,
    uint8_t* out_grid
);

char* pc_solve_grid_json(
    const uint8_t* grid,
    int width,
    int height,
    int sx,
    int sy,
    int gx,
    int gy,
    const char* algo,
    const char* heuristic,
    int allow_diag,
    double weight,
    int record_trace
);

char* pc_solve_mapf_json(
    const uint8_t* grid,
    int width,
    int height,
    const int* starts_xy,
    const int* goals_xy,
    int num_agents,
    int max_time
);

}
