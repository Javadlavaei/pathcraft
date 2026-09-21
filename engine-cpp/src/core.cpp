#include "pathcraft_core.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <limits>
#include <numeric>
#include <queue>
#include <random>
#include <sstream>
#include <unordered_map>
#include <unordered_set>

namespace pathcraft {

namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kSqrt2 = 1.4142135623730950488;
constexpr std::size_t kMaxIdaExpansions = 250000;

struct GridView {
    const std::uint8_t* data;
    int width;
    int height;

    inline bool in_bounds(int x, int y) const noexcept {
        return x >= 0 && y >= 0 && x < width && y < height;
    }

    inline int id(int x, int y) const noexcept {
        return y * width + x;
    }

    inline Point point(int idx) const noexcept {
        return Point{idx % width, idx / width};
    }

    inline std::uint8_t cell(int x, int y) const noexcept {
        return data[y * width + x];
    }

    inline bool passable(int x, int y) const noexcept {
        return in_bounds(x, y) && cell(x, y) > 0;
    }

    inline bool can_step(int x, int y, int nx, int ny) const noexcept {
        if (!passable(x, y) || !passable(nx, ny)) {
            return false;
        }
        const int dx = nx - x;
        const int dy = ny - y;
        if (dx != 0 && dy != 0) {
            return passable(x + dx, y) && passable(x, y + dy);
        }
        return true;
    }

    inline double step_cost(int x, int y, int nx, int ny) const noexcept {
        const double dist = (nx != x && ny != y) ? kSqrt2 : 1.0;
        return dist * static_cast<double>(cell(nx, ny));
    }

    inline std::size_t size() const noexcept {
        return static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
    }
};

constexpr std::array<std::pair<int, int>, 4> kDirs4 = {{
    {1, 0}, {-1, 0}, {0, 1}, {0, -1}
}};

constexpr std::array<std::pair<int, int>, 8> kDirs8 = {{
    {1, 0}, {-1, 0}, {0, 1}, {0, -1},
    {1, 1}, {1, -1}, {-1, 1}, {-1, -1}
}};

double compute_heuristic(Point a, Point b, const std::string& name) noexcept {
    const double dx = static_cast<double>(std::abs(a.x - b.x));
    const double dy = static_cast<double>(std::abs(a.y - b.y));
    if (name == "manhattan") {
        return dx + dy;
    }
    if (name == "euclidean") {
        return std::hypot(dx, dy);
    }
    if (name == "chebyshev") {
        return std::max(dx, dy);
    }
    const double mn = std::min(dx, dy);
    const double mx = std::max(dx, dy);
    return (kSqrt2 - 1.0) * mn + mx;
}

double elapsed_us_since(std::chrono::steady_clock::time_point t0) noexcept {
    const auto t1 = std::chrono::steady_clock::now();
    return std::chrono::duration<double, std::micro>(t1 - t0).count();
}

std::vector<Point> reconstruct_path(
    const GridView& g,
    const std::vector<int>& parent,
    int start_id,
    int goal_id
) {
    std::vector<Point> path;
    int cur = goal_id;
    std::size_t guard = 0;
    while (cur != -1 && guard <= g.size() + 2) {
        path.push_back(g.point(cur));
        if (cur == start_id) {
            break;
        }
        cur = parent[cur];
        ++guard;
    }
    std::reverse(path.begin(), path.end());
    return path;
}

struct HeapNode {
    double f;
    double g;
    int id;

    bool operator>(const HeapNode& other) const noexcept {
        if (f != other.f) {
            return f > other.f;
        }
        return g < other.g;
    }
};

using MinHeap = std::priority_queue<HeapNode, std::vector<HeapNode>, std::greater<HeapNode>>;

std::vector<Point> expand_jump_path(const std::vector<Point>& jump_nodes) {
    if (jump_nodes.size() <= 1) {
        return jump_nodes;
    }
    std::vector<Point> out;
    out.push_back(jump_nodes.front());
    for (std::size_t i = 1; i < jump_nodes.size(); ++i) {
        int x = jump_nodes[i - 1].x;
        int y = jump_nodes[i - 1].y;
        const int tx = jump_nodes[i].x;
        const int ty = jump_nodes[i].y;
        while (x != tx || y != ty) {
            if (x < tx) ++x;
            else if (x > tx) --x;
            if (y < ty) ++y;
            else if (y > ty) --y;
            out.push_back(Point{x, y});
        }
    }
    return out;
}

SolveResult solve_weighted_best_first(
    const GridView& g,
    Point start,
    Point goal,
    const std::string& algo,
    const std::string& heuristic,
    bool allow_diag,
    double weight,
    bool record_trace,
    std::chrono::steady_clock::time_point t0
) {
    SolveResult res;
    res.algorithm = algo;
    res.heuristic = heuristic;

    const std::size_t n = g.size();
    const int sid = g.id(start.x, start.y);
    const int gid = g.id(goal.x, goal.y);

    std::vector<double> g_score(n, kInf);
    std::vector<int> parent(n, -1);
    std::vector<std::uint8_t> closed(n, 0);

    const bool is_dijkstra = (algo == "dijkstra");
    const bool is_gbfs = (algo == "gbfs");
    const double w = is_dijkstra ? 0.0 : (is_gbfs ? 1.0 : std::max(1.0, weight));

    auto h_val = [&](Point p) noexcept {
        return is_dijkstra ? 0.0 : compute_heuristic(p, goal, heuristic);
    };

    MinHeap open;
    g_score[sid] = 0.0;
    const double h0 = h_val(start);
    open.push(HeapNode{is_gbfs ? h0 : (w * h0), 0.0, sid});
    res.generated = 1;

    while (!open.empty()) {
        const HeapNode cur = open.top();
        open.pop();
        if (closed[cur.id]) {
            continue;
        }
        closed[cur.id] = 1;
        ++res.expanded;
        const Point cp = g.point(cur.id);
        if (record_trace) {
            res.visited.push_back(cp);
        }
        if (cur.id == gid) {
            res.found = true;
            res.cost = g_score[gid];
            res.path = reconstruct_path(g, parent, sid, gid);
            res.elapsed_us = elapsed_us_since(t0);
            return res;
        }

        const std::size_t dir_count = allow_diag ? 8 : 4;
        for (std::size_t d = 0; d < dir_count; ++d) {
            const int dx = allow_diag ? kDirs8[d].first : kDirs4[d].first;
            const int dy = allow_diag ? kDirs8[d].second : kDirs4[d].second;
            const int nx = cp.x + dx;
            const int ny = cp.y + dy;
            if (!g.can_step(cp.x, cp.y, nx, ny)) {
                continue;
            }
            const int nid = g.id(nx, ny);
            if (closed[nid]) {
                continue;
            }
            const double ng = g_score[cur.id] + g.step_cost(cp.x, cp.y, nx, ny);
            if (ng + 1e-12 < g_score[nid]) {
                g_score[nid] = ng;
                parent[nid] = cur.id;
                const double nh = h_val(Point{nx, ny});
                const double nf = is_gbfs ? nh : (ng + w * nh);
                open.push(HeapNode{nf, ng, nid});
                ++res.generated;
            }
        }
    }

    res.elapsed_us = elapsed_us_since(t0);
    return res;
}

SolveResult solve_bidirectional_astar(
    const GridView& g,
    Point start,
    Point goal,
    const std::string& heuristic,
    bool allow_diag,
    bool record_trace,
    std::chrono::steady_clock::time_point t0
) {
    SolveResult res;
    res.algorithm = "bidir_astar";
    res.heuristic = heuristic;

    const std::size_t n = g.size();
    const int sid = g.id(start.x, start.y);
    const int gid = g.id(goal.x, goal.y);

    if (sid == gid) {
        res.found = true;
        res.cost = 0.0;
        res.path.push_back(start);
        res.elapsed_us = elapsed_us_since(t0);
        return res;
    }

    std::vector<double> gf(n, kInf);
    std::vector<double> gb(n, kInf);
    std::vector<int> pf(n, -1);
    std::vector<int> pb(n, -1);
    std::vector<std::uint8_t> cf(n, 0);
    std::vector<std::uint8_t> cb(n, 0);

    MinHeap open_f;
    MinHeap open_b;

    gf[sid] = 0.0;
    gb[gid] = 0.0;
    open_f.push(HeapNode{compute_heuristic(start, goal, heuristic), 0.0, sid});
    open_b.push(HeapNode{compute_heuristic(goal, start, heuristic), 0.0, gid});
    res.generated = 2;

    double mu = kInf;
    int meet = -1;

    auto prune = [](MinHeap& pq, const std::vector<std::uint8_t>& closed) {
        while (!pq.empty() && closed[pq.top().id]) {
            pq.pop();
        }
    };

    const std::size_t dir_count = allow_diag ? 8 : 4;

    while (!open_f.empty() && !open_b.empty()) {
        prune(open_f, cf);
        prune(open_b, cb);
        if (open_f.empty() || open_b.empty()) {
            break;
        }
        const double top_f = open_f.top().f;
        const double top_b = open_b.top().f;
        if (top_f >= mu - 1e-12 || top_b >= mu - 1e-12) {
            break;
        }

        if (top_f <= top_b) {
            const HeapNode cur = open_f.top();
            open_f.pop();
            cf[cur.id] = 1;
            ++res.expanded;
            const Point cp = g.point(cur.id);
            if (record_trace) {
                res.visited.push_back(cp);
            }
            for (std::size_t d = 0; d < dir_count; ++d) {
                const int dx = allow_diag ? kDirs8[d].first : kDirs4[d].first;
                const int dy = allow_diag ? kDirs8[d].second : kDirs4[d].second;
                const int nx = cp.x + dx;
                const int ny = cp.y + dy;
                if (!g.can_step(cp.x, cp.y, nx, ny)) {
                    continue;
                }
                const int nid = g.id(nx, ny);
                const double ng = gf[cur.id] + g.step_cost(cp.x, cp.y, nx, ny);
                if (ng + 1e-12 < gf[nid]) {
                    gf[nid] = ng;
                    pf[nid] = cur.id;
                    if (!cf[nid]) {
                        const double f = ng + compute_heuristic(Point{nx, ny}, goal, heuristic);
                        open_f.push(HeapNode{f, ng, nid});
                        ++res.generated;
                    }
                    if (std::isfinite(gb[nid]) && ng + gb[nid] < mu) {
                        mu = ng + gb[nid];
                        meet = nid;
                    }
                }
            }
        } else {
            const HeapNode cur = open_b.top();
            open_b.pop();
            cb[cur.id] = 1;
            ++res.expanded;
            const Point cp = g.point(cur.id);
            if (record_trace) {
                res.visited.push_back(cp);
            }
            for (std::size_t d = 0; d < dir_count; ++d) {
                const int dx = allow_diag ? kDirs8[d].first : kDirs4[d].first;
                const int dy = allow_diag ? kDirs8[d].second : kDirs4[d].second;
                const int nx = cp.x + dx;
                const int ny = cp.y + dy;
                if (!g.can_step(nx, ny, cp.x, cp.y)) {
                    continue;
                }
                const int nid = g.id(nx, ny);
                const double ng = gb[cur.id] + g.step_cost(nx, ny, cp.x, cp.y);
                if (ng + 1e-12 < gb[nid]) {
                    gb[nid] = ng;
                    pb[nid] = cur.id;
                    if (!cb[nid]) {
                        const double f = ng + compute_heuristic(Point{nx, ny}, start, heuristic);
                        open_b.push(HeapNode{f, ng, nid});
                        ++res.generated;
                    }
                    if (std::isfinite(gf[nid]) && gf[nid] + ng < mu) {
                        mu = gf[nid] + ng;
                        meet = nid;
                    }
                }
            }
        }
    }

    if (meet != -1 && std::isfinite(mu)) {
        res.found = true;
        res.cost = mu;
        auto left = reconstruct_path(g, pf, sid, meet);
        int cur = pb[meet];
        std::size_t guard = 0;
        while (cur != -1 && guard <= n + 2) {
            left.push_back(g.point(cur));
            if (cur == gid) {
                break;
            }
            cur = pb[cur];
            ++guard;
        }
        res.path = std::move(left);
    }

    res.elapsed_us = elapsed_us_since(t0);
    return res;
}

bool jps_jump(
    const GridView& g,
    int x,
    int y,
    int dx,
    int dy,
    Point goal,
    int& out_x,
    int& out_y
) {
    int cx = x;
    int cy = y;
    for (;;) {
        const int nx = cx + dx;
        const int ny = cy + dy;
        if (!g.can_step(cx, cy, nx, ny)) {
            return false;
        }
        cx = nx;
        cy = ny;
        if (cx == goal.x && cy == goal.y) {
            out_x = cx;
            out_y = cy;
            return true;
        }
        if (dx != 0 && dy != 0) {
            int tx = 0;
            int ty = 0;
            if (jps_jump(g, cx, cy, dx, 0, goal, tx, ty) ||
                jps_jump(g, cx, cy, 0, dy, goal, tx, ty)) {
                out_x = cx;
                out_y = cy;
                return true;
            }
        } else if (dx != 0) {
            const bool forced_down = g.passable(cx, cy + 1) && !g.passable(cx - dx, cy + 1);
            const bool forced_up = g.passable(cx, cy - 1) && !g.passable(cx - dx, cy - 1);
            if (forced_down || forced_up) {
                out_x = cx;
                out_y = cy;
                return true;
            }
        } else {
            const bool forced_right = g.passable(cx + 1, cy) && !g.passable(cx + 1, cy - dy);
            const bool forced_left = g.passable(cx - 1, cy) && !g.passable(cx - 1, cy - dy);
            if (forced_right || forced_left) {
                out_x = cx;
                out_y = cy;
                return true;
            }
        }
    }
}

std::vector<std::pair<int, int>> jps_pruned_dirs(
    const GridView& g,
    Point cur,
    Point par,
    bool has_parent
) {
    std::vector<std::pair<int, int>> dirs;
    if (!has_parent) {
        dirs.reserve(8);
        for (const auto& d : kDirs8) {
            if (g.can_step(cur.x, cur.y, cur.x + d.first, cur.y + d.second)) {
                dirs.push_back(d);
            }
        }
        return dirs;
    }

    const int dx = (cur.x - par.x == 0) ? 0 : ((cur.x - par.x > 0) ? 1 : -1);
    const int dy = (cur.y - par.y == 0) ? 0 : ((cur.y - par.y > 0) ? 1 : -1);

    if (dx != 0 && dy != 0) {
        if (g.passable(cur.x, cur.y + dy)) {
            dirs.emplace_back(0, dy);
        }
        if (g.passable(cur.x + dx, cur.y)) {
            dirs.emplace_back(dx, 0);
        }
        if (g.can_step(cur.x, cur.y, cur.x + dx, cur.y + dy)) {
            dirs.emplace_back(dx, dy);
        }
    } else if (dx != 0) {
        if (g.passable(cur.x + dx, cur.y)) {
            dirs.emplace_back(dx, 0);
        }
        if (g.passable(cur.x, cur.y + 1) && !g.passable(cur.x - dx, cur.y + 1)) {
            dirs.emplace_back(0, 1);
            if (g.can_step(cur.x, cur.y, cur.x + dx, cur.y + 1)) {
                dirs.emplace_back(dx, 1);
            }
        }
        if (g.passable(cur.x, cur.y - 1) && !g.passable(cur.x - dx, cur.y - 1)) {
            dirs.emplace_back(0, -1);
            if (g.can_step(cur.x, cur.y, cur.x + dx, cur.y - 1)) {
                dirs.emplace_back(dx, -1);
            }
        }
    } else {
        if (g.passable(cur.x, cur.y + dy)) {
            dirs.emplace_back(0, dy);
        }
        if (g.passable(cur.x + 1, cur.y) && !g.passable(cur.x + 1, cur.y - dy)) {
            dirs.emplace_back(1, 0);
            if (g.can_step(cur.x, cur.y, cur.x + 1, cur.y + dy)) {
                dirs.emplace_back(1, dy);
            }
        }
        if (g.passable(cur.x - 1, cur.y) && !g.passable(cur.x - 1, cur.y - dy)) {
            dirs.emplace_back(-1, 0);
            if (g.can_step(cur.x, cur.y, cur.x - 1, cur.y + dy)) {
                dirs.emplace_back(-1, dy);
            }
        }
    }
    return dirs;
}

SolveResult solve_jps(
    const GridView& g,
    Point start,
    Point goal,
    const std::string& heuristic,
    bool record_trace,
    std::chrono::steady_clock::time_point t0
) {
    SolveResult res;
    res.algorithm = "jps";
    res.heuristic = heuristic;

    const std::size_t n = g.size();
    const int sid = g.id(start.x, start.y);
    const int gid = g.id(goal.x, goal.y);

    std::vector<double> g_score(n, kInf);
    std::vector<int> parent(n, -1);
    std::vector<std::uint8_t> closed(n, 0);

    MinHeap open;
    g_score[sid] = 0.0;
    open.push(HeapNode{compute_heuristic(start, goal, "octile"), 0.0, sid});
    res.generated = 1;

    while (!open.empty()) {
        const HeapNode cur = open.top();
        open.pop();
        if (closed[cur.id]) {
            continue;
        }
        closed[cur.id] = 1;
        ++res.expanded;
        const Point cp = g.point(cur.id);
        if (record_trace) {
            res.visited.push_back(cp);
        }
        if (cur.id == gid) {
            res.found = true;
            res.cost = g_score[gid];
            res.path = expand_jump_path(reconstruct_path(g, parent, sid, gid));
            res.elapsed_us = elapsed_us_since(t0);
            return res;
        }

        const bool has_parent = (parent[cur.id] != -1);
        const Point par = has_parent ? g.point(parent[cur.id]) : Point{0, 0};
        const auto dirs = jps_pruned_dirs(g, cp, par, has_parent);

        for (const auto& [dx, dy] : dirs) {
            int jx = 0;
            int jy = 0;
            if (!jps_jump(g, cp.x, cp.y, dx, dy, goal, jx, jy)) {
                continue;
            }
            const int nid = g.id(jx, jy);
            if (closed[nid]) {
                continue;
            }
            const double adx = static_cast<double>(std::abs(jx - cp.x));
            const double ady = static_cast<double>(std::abs(jy - cp.y));
            const double dist = (kSqrt2 - 1.0) * std::min(adx, ady) + std::max(adx, ady);
            const double ng = g_score[cur.id] + dist;
            if (ng + 1e-12 < g_score[nid]) {
                g_score[nid] = ng;
                parent[nid] = cur.id;
                const double f = ng + compute_heuristic(Point{jx, jy}, goal, "octile");
                open.push(HeapNode{f, ng, nid});
                ++res.generated;
            }
        }
    }

    res.elapsed_us = elapsed_us_since(t0);
    return res;
}

bool line_of_sight_uniform(const GridView& g, Point a, Point b, std::uint8_t required_cost) noexcept {
    int x0 = a.x;
    int y0 = a.y;
    const int x1 = b.x;
    const int y1 = b.y;
    const int dx = std::abs(x1 - x0);
    const int dy = std::abs(y1 - y0);
    const int sx = (x0 < x1) ? 1 : -1;
    const int sy = (y0 < y1) ? 1 : -1;

    auto ok = [&](int x, int y) noexcept {
        return g.passable(x, y) && g.cell(x, y) == required_cost;
    };

    if (!ok(x0, y0) || !ok(x1, y1)) {
        return false;
    }

    if (dx == 0) {
        while (y0 != y1) {
            y0 += sy;
            if (!ok(x0, y0)) return false;
        }
        return true;
    }
    if (dy == 0) {
        while (x0 != x1) {
            x0 += sx;
            if (!ok(x0, y0)) return false;
        }
        return true;
    }

    int err = dx - dy;
    while (x0 != x1 || y0 != y1) {
        const int e2 = 2 * err;
        const bool step_x = (e2 > -dy);
        const bool step_y = (e2 < dx);
        if (step_x && step_y) {
            if (!ok(x0 + sx, y0) || !ok(x0, y0 + sy)) {
                return false;
            }
            err -= dy;
            err += dx;
            x0 += sx;
            y0 += sy;
        } else if (step_x) {
            err -= dy;
            x0 += sx;
        } else {
            err += dx;
            y0 += sy;
        }
        if (!ok(x0, y0)) {
            return false;
        }
    }
    return true;
}

SolveResult solve_theta_star(
    const GridView& g,
    Point start,
    Point goal,
    const std::string& heuristic,
    bool record_trace,
    std::chrono::steady_clock::time_point t0
) {
    SolveResult res;
    res.algorithm = "theta_star";
    res.heuristic = heuristic;

    const std::size_t n = g.size();
    const int sid = g.id(start.x, start.y);
    const int gid = g.id(goal.x, goal.y);

    std::vector<double> g_score(n, kInf);
    std::vector<int> parent(n, -1);
    std::vector<std::uint8_t> closed(n, 0);

    MinHeap open;
    g_score[sid] = 0.0;
    parent[sid] = sid;
    open.push(HeapNode{compute_heuristic(start, goal, "euclidean"), 0.0, sid});
    res.generated = 1;

    while (!open.empty()) {
        const HeapNode cur = open.top();
        open.pop();
        if (closed[cur.id]) {
            continue;
        }
        closed[cur.id] = 1;
        ++res.expanded;
        const Point cp = g.point(cur.id);
        if (record_trace) {
            res.visited.push_back(cp);
        }
        if (cur.id == gid) {
            res.found = true;
            res.cost = g_score[gid];
            parent[sid] = -1;
            res.path = reconstruct_path(g, parent, sid, gid);
            res.elapsed_us = elapsed_us_since(t0);
            return res;
        }

        const int pid = parent[cur.id];
        const Point pp = g.point(pid);

        for (const auto& [dx, dy] : kDirs8) {
            const int nx = cp.x + dx;
            const int ny = cp.y + dy;
            if (!g.can_step(cp.x, cp.y, nx, ny)) {
                continue;
            }
            const int nid = g.id(nx, ny);
            if (closed[nid]) {
                continue;
            }
            const std::uint8_t cost_here = g.cell(nx, ny);
            const bool can_shortcut =
                (pid != cur.id) &&
                (cost_here == g.cell(pp.x, pp.y)) &&
                line_of_sight_uniform(g, pp, Point{nx, ny}, cost_here);

            double ng = 0.0;
            int cand_parent = cur.id;
            if (can_shortcut) {
                const double euclid = std::hypot(
                    static_cast<double>(nx - pp.x),
                    static_cast<double>(ny - pp.y)
                );
                ng = g_score[pid] + euclid * static_cast<double>(cost_here);
                cand_parent = pid;
            } else {
                ng = g_score[cur.id] + g.step_cost(cp.x, cp.y, nx, ny);
                cand_parent = cur.id;
            }

            if (ng + 1e-12 < g_score[nid]) {
                g_score[nid] = ng;
                parent[nid] = cand_parent;
                const double f = ng + compute_heuristic(Point{nx, ny}, goal, "euclidean");
                open.push(HeapNode{f, ng, nid});
                ++res.generated;
            }
        }
    }

    res.elapsed_us = elapsed_us_since(t0);
    return res;
}

SolveResult solve_ida_star(
    const GridView& g,
    Point start,
    Point goal,
    const std::string& heuristic,
    bool allow_diag,
    bool record_trace,
    std::chrono::steady_clock::time_point t0
) {
    SolveResult res;
    res.algorithm = "ida_star";
    res.heuristic = heuristic;

    const std::size_t n = g.size();
    const int sid = g.id(start.x, start.y);
    const int gid = g.id(goal.x, goal.y);

    std::vector<std::uint8_t> in_path(n, 0);
    std::vector<Point> path;
    path.push_back(start);
    in_path[sid] = 1;

    std::unordered_set<int> trace_seen;
    const std::size_t dir_count = allow_diag ? 8 : 4;

    auto dfs = [&](auto& self, int cur_id, double g_cost, double bound) -> double {
        const Point cp = g.point(cur_id);
        const double f = g_cost + compute_heuristic(cp, goal, heuristic);
        if (f > bound + 1e-12) {
            return f;
        }
        if (cur_id == gid) {
            res.found = true;
            res.cost = g_cost;
            res.path = path;
            return -1.0;
        }
        if (res.expanded >= kMaxIdaExpansions) {
            res.capped = true;
            return kInf;
        }
        ++res.expanded;
        if (record_trace && trace_seen.insert(cur_id).second) {
            res.visited.push_back(cp);
        }

        double min_next = kInf;
        struct Succ {
            int id;
            double g;
            double h;
        };
        std::array<Succ, 8> succs{};
        std::size_t scount = 0;

        for (std::size_t d = 0; d < dir_count; ++d) {
            const int dx = allow_diag ? kDirs8[d].first : kDirs4[d].first;
            const int dy = allow_diag ? kDirs8[d].second : kDirs4[d].second;
            const int nx = cp.x + dx;
            const int ny = cp.y + dy;
            if (!g.can_step(cp.x, cp.y, nx, ny)) {
                continue;
            }
            const int nid = g.id(nx, ny);
            if (in_path[nid]) {
                continue;
            }
            const double ng = g_cost + g.step_cost(cp.x, cp.y, nx, ny);
            const double nh = compute_heuristic(Point{nx, ny}, goal, heuristic);
            succs[scount++] = Succ{nid, ng, nh};
            ++res.generated;
        }

        for (std::size_t i = 1; i < scount; ++i) {
            const Succ key = succs[i];
            std::size_t j = i;
            while (j > 0 && (key.g + key.h) < (succs[j - 1].g + succs[j - 1].h)) {
                succs[j] = succs[j - 1];
                --j;
            }
            succs[j] = key;
        }

        for (std::size_t i = 0; i < scount; ++i) {
            const int nid = succs[i].id;
            in_path[nid] = 1;
            path.push_back(g.point(nid));
            const double t = self(self, nid, succs[i].g, bound);
            if (t < 0.0) {
                return -1.0;
            }
            if (res.capped) {
                return kInf;
            }
            if (t < min_next) {
                min_next = t;
            }
            path.pop_back();
            in_path[nid] = 0;
        }
        return min_next;
    };

    double bound = compute_heuristic(start, goal, heuristic);
    res.generated = 1;
    while (!res.found && !res.capped) {
        const double next_bound = dfs(dfs, sid, 0.0, bound);
        if (next_bound < 0.0 || !std::isfinite(next_bound)) {
            break;
        }
        bound = next_bound;
    }

    res.elapsed_us = elapsed_us_since(t0);
    return res;
}

SolveResult solve_ara_star(
    const GridView& g,
    Point start,
    Point goal,
    const std::string& heuristic,
    bool allow_diag,
    double weight,
    bool record_trace,
    std::chrono::steady_clock::time_point t0
) {
    SolveResult res;
    res.algorithm = "ara_star";
    res.heuristic = heuristic;

    const std::size_t n = g.size();
    const int sid = g.id(start.x, start.y);
    const int gid = g.id(goal.x, goal.y);

    std::vector<double> g_score(n, kInf);
    std::vector<double> v_score(n, kInf);
    std::vector<int> parent(n, -1);
    std::vector<std::uint8_t> in_closed(n, 0);
    std::vector<std::uint8_t> in_incons(n, 0);
    std::vector<int> open_nodes;
    std::vector<int> incons_nodes;

    g_score[sid] = 0.0;
    open_nodes.push_back(sid);
    res.generated = 1;

    const double eps_start = std::max(2.5, weight);
    const std::size_t dir_count = allow_diag ? 8 : 4;
    std::unordered_set<int> trace_seen;

    double eps = eps_start;
    for (;;) {
        auto key = [&](int id) noexcept {
            return g_score[id] + eps * compute_heuristic(g.point(id), goal, heuristic);
        };

        std::fill(in_closed.begin(), in_closed.end(), 0);
        std::fill(in_incons.begin(), in_incons.end(), 0);

        MinHeap open;
        for (int id : open_nodes) {
            open.push(HeapNode{key(id), g_score[id], id});
        }
        open_nodes.clear();

        while (!open.empty()) {
            const double top_key = open.top().f;
            if (std::isfinite(g_score[gid]) && key(gid) <= top_key + 1e-12) {
                break;
            }
            const HeapNode cur = open.top();
            open.pop();
            if (in_closed[cur.id] || std::abs(cur.f - key(cur.id)) > 1e-10) {
                continue;
            }
            v_score[cur.id] = g_score[cur.id];
            in_closed[cur.id] = 1;
            ++res.expanded;
            const Point cp = g.point(cur.id);
            if (record_trace && trace_seen.insert(cur.id).second) {
                res.visited.push_back(cp);
            }

            for (std::size_t d = 0; d < dir_count; ++d) {
                const int dx = allow_diag ? kDirs8[d].first : kDirs4[d].first;
                const int dy = allow_diag ? kDirs8[d].second : kDirs4[d].second;
                const int nx = cp.x + dx;
                const int ny = cp.y + dy;
                if (!g.can_step(cp.x, cp.y, nx, ny)) {
                    continue;
                }
                const int nid = g.id(nx, ny);
                const double ng = g_score[cur.id] + g.step_cost(cp.x, cp.y, nx, ny);
                if (ng + 1e-12 < g_score[nid]) {
                    g_score[nid] = ng;
                    parent[nid] = cur.id;
                    if (!in_closed[nid]) {
                        open.push(HeapNode{key(nid), ng, nid});
                        ++res.generated;
                    } else if (!in_incons[nid]) {
                        in_incons[nid] = 1;
                        incons_nodes.push_back(nid);
                    }
                }
            }
        }

        if (std::isfinite(g_score[gid])) {
            res.found = true;
            res.cost = g_score[gid];
            res.path = reconstruct_path(g, parent, sid, gid);
            res.anytime_steps.push_back(AnytimeStep{
                .epsilon = eps,
                .cost = g_score[gid],
                .expanded = res.expanded,
                .elapsed_us = elapsed_us_since(t0),
            });
        } else {
            break;
        }

        if (eps <= 1.0 + 1e-9) {
            break;
        }
        eps = std::max(1.0, eps - 0.5);

        std::vector<std::uint8_t> queued(n, 0);
        while (!open.empty()) {
            const int id = open.top().id;
            open.pop();
            if (!in_closed[id] && !queued[id]) {
                queued[id] = 1;
                open_nodes.push_back(id);
            }
        }
        for (int id : incons_nodes) {
            if (!queued[id]) {
                queued[id] = 1;
                open_nodes.push_back(id);
            }
        }
        incons_nodes.clear();
    }

    res.elapsed_us = elapsed_us_since(t0);
    return res;
}

double hash_noise(int x, int y, std::uint32_t seed) noexcept {
    std::uint32_t h = seed;
    h ^= static_cast<std::uint32_t>(x) * 374761393u;
    h ^= static_cast<std::uint32_t>(y) * 668265263u;
    h = (h ^ (h >> 13)) * 1274126177u;
    h ^= (h >> 16);
    return static_cast<double>(h & 0xFFFFu) / 65535.0;
}

double smooth_noise(double x, double y, std::uint32_t seed) noexcept {
    const int x0 = static_cast<int>(std::floor(x));
    const int y0 = static_cast<int>(std::floor(y));
    const double fx = x - x0;
    const double fy = y - y0;
    const double sx = fx * fx * (3.0 - 2.0 * fx);
    const double sy = fy * fy * (3.0 - 2.0 * fy);
    const double n00 = hash_noise(x0, y0, seed);
    const double n10 = hash_noise(x0 + 1, y0, seed);
    const double n01 = hash_noise(x0, y0 + 1, seed);
    const double n11 = hash_noise(x0 + 1, y0 + 1, seed);
    const double ix0 = n00 + (n10 - n00) * sx;
    const double ix1 = n01 + (n11 - n01) * sx;
    return ix0 + (ix1 - ix0) * sy;
}

std::vector<int> bfs_distance_to_goal(const GridView& g, Point goal) {
    const int inf = 1'000'000;
    std::vector<int> dist(g.size(), inf);
    if (!g.passable(goal.x, goal.y)) {
        return dist;
    }
    const int gid = g.id(goal.x, goal.y);
    std::queue<int> q;
    dist[gid] = 0;
    q.push(gid);
    while (!q.empty()) {
        const int cur = q.front();
        q.pop();
        const Point cp = g.point(cur);
        for (const auto& [dx, dy] : kDirs4) {
            const int nx = cp.x + dx;
            const int ny = cp.y + dy;
            if (!g.passable(nx, ny)) {
                continue;
            }
            const int nid = g.id(nx, ny);
            if (dist[nid] == inf) {
                dist[nid] = dist[cur] + 1;
                q.push(nid);
            }
        }
    }
    return dist;
}

bool verify_mapf_collision_free(const std::vector<std::vector<Point>>& trajs) {
    int makespan = 0;
    for (const auto& tr : trajs) {
        if (tr.empty()) {
            return false;
        }
        makespan = std::max(makespan, static_cast<int>(tr.size()) - 1);
    }
    auto pos_at = [](const std::vector<Point>& tr, int t) -> Point {
        return (t < static_cast<int>(tr.size())) ? tr[t] : tr.back();
    };
    const std::size_t k = trajs.size();
    for (int t = 0; t <= makespan; ++t) {
        for (std::size_t i = 0; i < k; ++i) {
            const Point pi = pos_at(trajs[i], t);
            for (std::size_t j = i + 1; j < k; ++j) {
                const Point pj = pos_at(trajs[j], t);
                if (pi.x == pj.x && pi.y == pj.y) {
                    return false;
                }
                if (t > 0) {
                    const Point pi_prev = pos_at(trajs[i], t - 1);
                    const Point pj_prev = pos_at(trajs[j], t - 1);
                    if (pi_prev.x == pj.x && pi_prev.y == pj.y &&
                        pj_prev.x == pi.x && pj_prev.y == pi.y) {
                        return false;
                    }
                }
            }
        }
    }
    return true;
}

bool try_prioritized_mapf(
    const GridView& g,
    const std::vector<Point>& starts,
    const std::vector<Point>& goals,
    const std::vector<int>& order,
    int max_time,
    std::vector<std::vector<Point>>& out_trajs
) {
    const std::size_t num_cells = g.size();
    const std::size_t k = starts.size();
    out_trajs.assign(k, {});

    auto vertex_key = [num_cells](int t, int cell_id) -> std::uint64_t {
        return (static_cast<std::uint64_t>(t) << 32) | static_cast<std::uint32_t>(cell_id);
    };
    auto edge_key = [](int t, int from_id, int to_id) -> std::uint64_t {
        return (static_cast<std::uint64_t>(t) << 40) ^
               (static_cast<std::uint64_t>(from_id) << 20) ^
               static_cast<std::uint64_t>(to_id);
    };

    std::unordered_set<std::uint64_t> reserved_v;
    std::unordered_set<std::uint64_t> reserved_e;
    std::vector<int> max_reserved_time(num_cells, -1);

    constexpr std::array<std::pair<int, int>, 5> kActions = {{
        {0, 0}, {1, 0}, {-1, 0}, {0, 1}, {0, -1}
    }};

    for (int agent_idx : order) {
        const Point s = starts[agent_idx];
        const Point goal = goals[agent_idx];
        if (!g.passable(s.x, s.y) || !g.passable(goal.x, goal.y)) {
            return false;
        }
        const int sid = g.id(s.x, s.y);
        const int gid = g.id(goal.x, goal.y);
        if (reserved_v.contains(vertex_key(0, sid))) {
            return false;
        }

        const auto h_table = bfs_distance_to_goal(g, goal);
        if (h_table[sid] >= 1'000'000) {
            return false;
        }

        struct StNode {
            int f;
            int t;
            int cell;
            bool operator>(const StNode& o) const noexcept {
                if (f != o.f) return f > o.f;
                return t > o.t;
            }
        };

        std::priority_queue<StNode, std::vector<StNode>, std::greater<StNode>> open;
        std::unordered_set<std::uint64_t> closed;
        std::unordered_map<std::uint64_t, std::uint64_t> parent;

        const std::uint64_t start_key = vertex_key(0, sid);
        open.push(StNode{h_table[sid], 0, sid});
        bool found = false;
        std::uint64_t goal_state = 0;

        while (!open.empty()) {
            const StNode cur = open.top();
            open.pop();
            const std::uint64_t ckey = vertex_key(cur.t, cur.cell);
            if (closed.contains(ckey)) {
                continue;
            }
            closed.insert(ckey);

            if (cur.cell == gid && cur.t > max_reserved_time[gid]) {
                found = true;
                goal_state = ckey;
                break;
            }
            if (cur.t >= max_time) {
                continue;
            }
            const Point cp = g.point(cur.cell);
            for (const auto& [dx, dy] : kActions) {
                const int nx = cp.x + dx;
                const int ny = cp.y + dy;
                if (!g.passable(nx, ny)) {
                    continue;
                }
                const int nid = g.id(nx, ny);
                const int nt = cur.t + 1;
                const std::uint64_t nkey = vertex_key(nt, nid);
                if (closed.contains(nkey) || reserved_v.contains(nkey)) {
                    continue;
                }
                if (dx != 0 || dy != 0) {
                    if (reserved_e.contains(edge_key(cur.t, nid, cur.cell))) {
                        continue;
                    }
                }
                if (h_table[nid] >= 1'000'000 || nt + h_table[nid] > max_time) {
                    continue;
                }
                if (!parent.contains(nkey)) {
                    parent[nkey] = ckey;
                    open.push(StNode{nt + h_table[nid], nt, nid});
                }
            }
        }

        if (!found) {
            return false;
        }

        std::vector<int> cell_seq;
        std::uint64_t cur = goal_state;
        for (;;) {
            const int cell = static_cast<int>(cur & 0xFFFFFFFFu);
            cell_seq.push_back(cell);
            if (cur == start_key) {
                break;
            }
            cur = parent.at(cur);
        }
        std::reverse(cell_seq.begin(), cell_seq.end());

        std::vector<Point> traj;
        traj.reserve(cell_seq.size());
        for (std::size_t t = 0; t < cell_seq.size(); ++t) {
            const int c = cell_seq[t];
            traj.push_back(g.point(c));
            reserved_v.insert(vertex_key(static_cast<int>(t), c));
            max_reserved_time[c] = std::max(max_reserved_time[c], static_cast<int>(t));
            if (t > 0 && cell_seq[t] != cell_seq[t - 1]) {
                reserved_e.insert(edge_key(static_cast<int>(t - 1), cell_seq[t - 1], cell_seq[t]));
            }
        }
        const int goal_cell = cell_seq.back();
        for (int t = static_cast<int>(cell_seq.size()); t <= max_time; ++t) {
            reserved_v.insert(vertex_key(t, goal_cell));
        }
        max_reserved_time[goal_cell] = max_time;
        out_trajs[agent_idx] = std::move(traj);
    }

    return verify_mapf_collision_free(out_trajs);
}

char* dup_cstr(const std::string& s) {
    char* ptr = static_cast<char*>(std::malloc(s.size() + 1));
    if (ptr == nullptr) {
        return nullptr;
    }
    std::memcpy(ptr, s.c_str(), s.size() + 1);
    return ptr;
}

void write_points_json(std::ostringstream& oss, const std::vector<Point>& pts) {
    oss << '[';
    for (std::size_t i = 0; i < pts.size(); ++i) {
        if (i > 0) oss << ',';
        oss << '[' << pts[i].x << ',' << pts[i].y << ']';
    }
    oss << ']';
}

}

std::vector<std::uint8_t> generate_map(
    int width,
    int height,
    const std::string& kind,
    std::uint32_t seed,
    double density
) {
    const int w = std::max(5, width);
    const int h = std::max(5, height);
    std::vector<std::uint8_t> grid(static_cast<std::size_t>(w) * static_cast<std::size_t>(h), 1);
    std::mt19937 rng(seed);

    auto set_cell = [&](int x, int y, std::uint8_t val) {
        if (x >= 0 && y >= 0 && x < w && y < h) {
            grid[y * w + x] = val;
        }
    };

    if (kind == "maze") {
        std::fill(grid.begin(), grid.end(), 0);
        std::vector<Point> stack;
        const int sx = 1;
        const int sy = 1;
        set_cell(sx, sy, 1);
        stack.push_back(Point{sx, sy});

        while (!stack.empty()) {
            const Point cur = stack.back();
            std::vector<std::pair<int, int>> candidates;
            for (const auto& [dx, dy] : kDirs4) {
                const int nx = cur.x + dx * 2;
                const int ny = cur.y + dy * 2;
                if (nx > 0 && ny > 0 && nx < w - 1 && ny < h - 1 && grid[ny * w + nx] == 0) {
                    candidates.emplace_back(dx, dy);
                }
            }
            if (candidates.empty()) {
                stack.pop_back();
                continue;
            }
            std::uniform_int_distribution<std::size_t> dist(0, candidates.size() - 1);
            const auto [dx, dy] = candidates[dist(rng)];
            set_cell(cur.x + dx, cur.y + dy, 1);
            set_cell(cur.x + dx * 2, cur.y + dy * 2, 1);
            stack.push_back(Point{cur.x + dx * 2, cur.y + dy * 2});
        }
        std::uniform_real_distribution<double> braid(0.0, 1.0);
        for (int y = 1; y < h - 1; ++y) {
            for (int x = 1; x < w - 1; ++x) {
                if (grid[y * w + x] == 0 && braid(rng) < 0.08) {
                    set_cell(x, y, 1);
                }
            }
        }
    } else if (kind == "terrain") {
        for (int y = 0; y < h; ++y) {
            for (int x = 0; x < w; ++x) {
                const double n1 = smooth_noise(x * 0.08, y * 0.08, seed);
                const double n2 = smooth_noise(x * 0.2, y * 0.2, seed + 1337u);
                const double v = 0.65 * n1 + 0.35 * n2;
                if (v > 0.78 - 0.12 * density) {
                    set_cell(x, y, 0);
                } else if (v > 0.62) {
                    set_cell(x, y, 7);
                } else if (v > 0.48) {
                    set_cell(x, y, 4);
                } else if (v > 0.34) {
                    set_cell(x, y, 2);
                } else {
                    set_cell(x, y, 1);
                }
            }
        }
    } else if (kind == "warehouse") {
        for (int y = 2; y < h - 2; ++y) {
            if (y % 5 == 0 || y % 5 == 1) {
                for (int x = 2; x < w - 2; ++x) {
                    if (x % 7 != 0 && x % 7 != 6) {
                        set_cell(x, y, 0);
                    }
                }
            }
        }
    } else if (kind == "rooms") {
        std::fill(grid.begin(), grid.end(), 0);
        const int room_count = std::max(6, (w * h) / 220);
        std::vector<Point> centers;
        std::uniform_int_distribution<int> r_w(4, std::max(5, w / 5));
        std::uniform_int_distribution<int> r_h(4, std::max(5, h / 5));
        for (int i = 0; i < room_count; ++i) {
            const int rw = std::min(r_w(rng), w - 3);
            const int rh = std::min(r_h(rng), h - 3);
            std::uniform_int_distribution<int> rx_d(1, std::max(1, w - rw - 2));
            std::uniform_int_distribution<int> ry_d(1, std::max(1, h - rh - 2));
            const int rx = rx_d(rng);
            const int ry = ry_d(rng);
            for (int y = ry; y < ry + rh; ++y) {
                for (int x = rx; x < rx + rw; ++x) {
                    set_cell(x, y, 1);
                }
            }
            const Point c{rx + rw / 2, ry + rh / 2};
            if (!centers.empty()) {
                const Point p = centers.back();
                int x = p.x;
                int y = p.y;
                while (x != c.x) {
                    set_cell(x, y, 1);
                    x += (x < c.x) ? 1 : -1;
                }
                while (y != c.y) {
                    set_cell(x, y, 1);
                    y += (y < c.y) ? 1 : -1;
                }
            }
            centers.push_back(c);
        }
    } else {
        const double clamped = std::clamp(density, 0.0, 0.45);
        std::uniform_real_distribution<double> prob(0.0, 1.0);
        for (int y = 0; y < h; ++y) {
            for (int x = 0; x < w; ++x) {
                if (prob(rng) < clamped * 0.65) {
                    set_cell(x, y, 0);
                }
            }
        }
        const int blocks = std::max(3, static_cast<int>((w * h) * clamped / 90.0));
        std::uniform_int_distribution<int> bx_d(2, std::max(2, w - 5));
        std::uniform_int_distribution<int> by_d(2, std::max(2, h - 5));
        std::uniform_int_distribution<int> bs_d(2, 4);
        for (int i = 0; i < blocks; ++i) {
            const int bx = bx_d(rng);
            const int by = by_d(rng);
            const int bw = bs_d(rng);
            const int bh = bs_d(rng);
            for (int y = by; y < std::min(h - 1, by + bh); ++y) {
                for (int x = bx; x < std::min(w - 1, bx + bw); ++x) {
                    set_cell(x, y, 0);
                }
            }
        }
    }

    set_cell(1, 1, 1);
    set_cell(w - 2, h - 2, 1);
    return grid;
}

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
) {
    const auto t0 = std::chrono::steady_clock::now();
    const GridView g{grid, width, height};
    SolveResult empty;
    empty.algorithm = algo;
    empty.heuristic = heuristic;

    if (grid == nullptr || width <= 0 || height <= 0 ||
        !g.passable(start.x, start.y) || !g.passable(goal.x, goal.y)) {
        empty.elapsed_us = elapsed_us_since(t0);
        return empty;
    }

    if (algo == "dijkstra" || algo == "gbfs" || algo == "astar") {
        return solve_weighted_best_first(
            g, start, goal, algo, heuristic, allow_diag, weight, record_trace, t0
        );
    }
    if (algo == "bidir_astar") {
        return solve_bidirectional_astar(g, start, goal, heuristic, allow_diag, record_trace, t0);
    }
    if (algo == "jps") {
        return solve_jps(g, start, goal, heuristic, record_trace, t0);
    }
    if (algo == "theta_star") {
        return solve_theta_star(g, start, goal, heuristic, record_trace, t0);
    }
    if (algo == "ida_star") {
        return solve_ida_star(g, start, goal, heuristic, allow_diag, record_trace, t0);
    }
    if (algo == "ara_star") {
        return solve_ara_star(g, start, goal, heuristic, allow_diag, weight, record_trace, t0);
    }

    return solve_weighted_best_first(
        g, start, goal, "astar", heuristic, allow_diag, weight, record_trace, t0
    );
}

MapfResult solve_mapf(
    const std::uint8_t* grid,
    int width,
    int height,
    const std::vector<Point>& starts,
    const std::vector<Point>& goals,
    int max_time
) {
    const auto t0 = std::chrono::steady_clock::now();
    MapfResult res;
    if (grid == nullptr || width <= 0 || height <= 0 ||
        starts.empty() || starts.size() != goals.size()) {
        res.elapsed_us = elapsed_us_since(t0);
        return res;
    }

    const GridView g{grid, width, height};
    const int k = static_cast<int>(starts.size());
    std::vector<int> order(k);
    std::iota(order.begin(), order.end(), 0);
    std::sort(order.begin(), order.end(), [&](int a, int b) {
        const int da = std::abs(starts[a].x - goals[a].x) + std::abs(starts[a].y - goals[a].y);
        const int db = std::abs(starts[b].x - goals[b].x) + std::abs(starts[b].y - goals[b].y);
        return da > db;
    });

    std::vector<std::vector<Point>> trajs;
    bool ok = try_prioritized_mapf(g, starts, goals, order, max_time, trajs);
    if (!ok) {
        std::reverse(order.begin(), order.end());
        ok = try_prioritized_mapf(g, starts, goals, order, max_time, trajs);
    }

    if (ok) {
        res.solved = true;
        res.collision_free = verify_mapf_collision_free(trajs);
        int makespan = 0;
        int soc = 0;
        for (const auto& tr : trajs) {
            const int len = std::max(0, static_cast<int>(tr.size()) - 1);
            makespan = std::max(makespan, len);
            soc += len;
        }
        res.makespan = makespan;
        res.sum_of_costs = soc;
        res.trajectories = std::move(trajs);
    }
    res.elapsed_us = elapsed_us_since(t0);
    return res;
}

}

extern "C" {

const char* pc_core_version(void) {
    return "0.1.0";
}

void pc_free_string(char* ptr) {
    std::free(ptr);
}

int pc_generate_map(
    int width,
    int height,
    const char* kind,
    uint32_t seed,
    double density,
    uint8_t* out_grid
) {
    if (out_grid == nullptr || width <= 0 || height <= 0) {
        return -1;
    }
    const std::string kind_str = (kind != nullptr) ? kind : "open_obstacles";
    const auto grid = pathcraft::generate_map(width, height, kind_str, seed, density);
    std::memcpy(out_grid, grid.data(), grid.size());
    return 0;
}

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
) {
    const std::string algo_str = (algo != nullptr) ? algo : "astar";
    const std::string h_str = (heuristic != nullptr) ? heuristic : "octile";
    const auto res = pathcraft::solve_grid(
        grid,
        width,
        height,
        pathcraft::Point{sx, sy},
        pathcraft::Point{gx, gy},
        algo_str,
        h_str,
        allow_diag != 0,
        weight,
        record_trace != 0
    );

    std::ostringstream oss;
    oss << std::fixed << std::setprecision(4);
    oss << '{'
        << "\"algorithm\":\"" << res.algorithm << "\","
        << "\"heuristic\":\"" << res.heuristic << "\","
        << "\"found\":" << (res.found ? "true" : "false") << ','
        << "\"capped\":" << (res.capped ? "true" : "false") << ','
        << "\"cost\":" << res.cost << ','
        << "\"expanded\":" << res.expanded << ','
        << "\"generated\":" << res.generated << ','
        << "\"elapsed_us\":" << res.elapsed_us << ','
        << "\"path\":";
    pathcraft::write_points_json(oss, res.path);
    oss << ",\"visited\":";
    pathcraft::write_points_json(oss, res.visited);
    oss << ",\"anytime_steps\":[";
    for (std::size_t i = 0; i < res.anytime_steps.size(); ++i) {
        const auto& st = res.anytime_steps[i];
        if (i > 0) oss << ',';
        oss << "{\"epsilon\":" << st.epsilon
            << ",\"cost\":" << st.cost
            << ",\"expanded\":" << st.expanded
            << ",\"elapsed_us\":" << st.elapsed_us << '}';
    }
    oss << "]}";
    return pathcraft::dup_cstr(oss.str());
}

char* pc_solve_mapf_json(
    const uint8_t* grid,
    int width,
    int height,
    const int* starts_xy,
    const int* goals_xy,
    int num_agents,
    int max_time
) {
    std::vector<pathcraft::Point> starts;
    std::vector<pathcraft::Point> goals;
    if (starts_xy != nullptr && goals_xy != nullptr && num_agents > 0) {
        starts.reserve(static_cast<std::size_t>(num_agents));
        goals.reserve(static_cast<std::size_t>(num_agents));
        for (int i = 0; i < num_agents; ++i) {
            starts.push_back(pathcraft::Point{starts_xy[2 * i], starts_xy[2 * i + 1]});
            goals.push_back(pathcraft::Point{goals_xy[2 * i], goals_xy[2 * i + 1]});
        }
    }

    const auto res = pathcraft::solve_mapf(grid, width, height, starts, goals, max_time);
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(4);
    oss << '{'
        << "\"solved\":" << (res.solved ? "true" : "false") << ','
        << "\"collision_free\":" << (res.collision_free ? "true" : "false") << ','
        << "\"makespan\":" << res.makespan << ','
        << "\"sum_of_costs\":" << res.sum_of_costs << ','
        << "\"elapsed_us\":" << res.elapsed_us << ','
        << "\"trajectories\":[";
    for (std::size_t i = 0; i < res.trajectories.size(); ++i) {
        if (i > 0) oss << ',';
        pathcraft::write_points_json(oss, res.trajectories[i]);
    }
    oss << "]}";
    return pathcraft::dup_cstr(oss.str());
}

}
