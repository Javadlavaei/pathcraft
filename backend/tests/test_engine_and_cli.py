from __future__ import annotations

import json
import math

import pytest

from pathcraft.cli import main as cli_main
from pathcraft.config import SUPPORTED_ALGORITHMS
from pathcraft.native_bridge import NativePathcraftBridge


def test_native_bridge_uses_cpp20() -> None:
    bridge = NativePathcraftBridge()
    assert bridge.using_native is True
    assert bridge.engine_name == "cpp20"
    assert bridge.core_version == "0.1.0"


def test_all_eight_algorithms_and_optimality_parity() -> None:
    bridge = NativePathcraftBridge()
    size = 32
    grid = bridge.generate_map(size, size, kind="open_obstacles", seed=42, density=0.22)
    results = {}
    for algo in SUPPORTED_ALGORITHMS:
        h = "euclidean" if algo == "theta_star" else "octile"
        w = 2.5 if algo == "ara_star" else 1.0
        res = bridge.solve_grid(
            grid,
            size,
            size,
            (1, 1),
            (size - 2, size - 2),
            algo=algo,
            heuristic=h,
            allow_diag=True,
            weight=w,
            record_trace=True,
        )
        results[algo] = res

    dijk_cost = results["dijkstra"]["cost"]
    assert results["dijkstra"]["found"] is True
    for opt in ("astar", "bidir_astar", "jps", "ara_star"):
        assert results[opt]["found"] is True
        assert math.isclose(results[opt]["cost"], dijk_cost, abs_tol=1e-4)

    assert results["gbfs"]["found"] is True
    assert results["theta_star"]["found"] is True
    assert results["theta_star"]["cost"] <= dijk_cost + 1e-4
    assert len(results["ara_star"]["anytime_steps"]) >= 1
    if not results["ida_star"]["capped"]:
        assert results["ida_star"]["found"] is True
        assert math.isclose(results["ida_star"]["cost"], dijk_cost, abs_tol=1e-4)


def test_mapf_six_agents_collision_free() -> None:
    bridge = NativePathcraftBridge()
    size = 24
    grid = bridge.generate_map(size, size, kind="warehouse", seed=11, density=0.2)
    starts = [(1, 3), (1, 8), (1, 13), (22, 3), (22, 8), (22, 13)]
    goals = [(22, 13), (22, 8), (22, 3), (1, 13), (1, 8), (1, 3)]
    for x, y in [*starts, *goals]:
        grid[y * size + x] = 1
    res = bridge.solve_mapf(grid, size, size, starts, goals, max_time=120)
    assert res["solved"] is True
    assert res["collision_free"] is True
    assert len(res["trajectories"]) == 6


def test_cli_subcommands_json(capsys: pytest.CaptureFixture[str]) -> None:
    assert cli_main(["solve", "--size", "24", "--algo", "jps", "--json"]) == 0
    solve_out = json.loads(capsys.readouterr().out)
    assert solve_out["engine"] == "cpp20"
    assert solve_out["found"] is True

    assert cli_main(["bench", "--size", "32", "--json"]) == 0
    bench_out = json.loads(capsys.readouterr().out)
    assert bench_out["engine"] == "cpp20"
    assert len(bench_out["results"]) == 7

    assert cli_main(["mapf", "--size", "24", "--agents", "6", "--json"]) == 0
    mapf_out = json.loads(capsys.readouterr().out)
    assert mapf_out["engine"] == "cpp20"
    assert mapf_out["collision_free"] is True
