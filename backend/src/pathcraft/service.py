from __future__ import annotations

from typing import Any

from pathcraft.config import OPTIMAL_ALGORITHMS
from pathcraft.native_bridge import NativePathcraftBridge
from pathcraft.storage import BenchmarkStorage


class PathcraftService:
    def __init__(
        self,
        bridge: NativePathcraftBridge | None = None,
        storage: BenchmarkStorage | None = None,
    ) -> None:
        self.bridge = bridge or NativePathcraftBridge()
        self.storage = storage or BenchmarkStorage()

    def generate_map(
        self,
        *,
        width: int,
        height: int,
        kind: str,
        seed: int,
        density: float,
    ) -> dict[str, Any]:
        grid = self.bridge.generate_map(width, height, kind=kind, seed=seed, density=density)
        return {
            "width": width,
            "height": height,
            "kind": kind,
            "seed": seed,
            "density": density,
            "engine": self.bridge.engine_name,
            "start": [1, 1],
            "goal": [width - 2, height - 2],
            "grid": grid,
        }

    def solve(
        self,
        *,
        grid: list[int],
        width: int,
        height: int,
        start: tuple[int, int],
        goal: tuple[int, int],
        algorithm: str,
        heuristic: str,
        allow_diag: bool,
        weight: float,
        record_trace: bool,
    ) -> dict[str, Any]:
        res = self.bridge.solve_grid(
            grid,
            width,
            height,
            start,
            goal,
            algo=algorithm,
            heuristic=heuristic,
            allow_diag=allow_diag,
            weight=weight,
            record_trace=record_trace,
        )
        res["engine"] = self.bridge.engine_name
        return res

    def compare(
        self,
        *,
        grid: list[int],
        width: int,
        height: int,
        start: tuple[int, int],
        goal: tuple[int, int],
        algorithms: list[str],
        heuristic: str,
        allow_diag: bool,
        weight: float,
        record_trace: bool,
        map_kind: str = "custom",
        seed: int = 0,
        persist: bool = True,
    ) -> dict[str, Any]:
        results: list[dict[str, Any]] = []
        for algo in algorithms:
            res = self.bridge.solve_grid(
                grid,
                width,
                height,
                start,
                goal,
                algo=algo,
                heuristic=heuristic,
                allow_diag=allow_diag,
                weight=weight,
                record_trace=record_trace,
            )
            results.append(res)

        optimal_candidates = [
            float(r["cost"])
            for r in results
            if r["found"] and r["algorithm"] in OPTIMAL_ALGORITHMS
        ]
        if not optimal_candidates:
            optimal_candidates = [float(r["cost"]) for r in results if r["found"]]
        optimal_cost = min(optimal_candidates) if optimal_candidates else 0.0

        for r in results:
            if r["found"] and optimal_cost > 0.0:
                r["optimality_ratio"] = round((float(r["cost"]) / optimal_cost) * 100.0, 2)
            else:
                r["optimality_ratio"] = 0.0

        run_id: int | None = None
        if persist:
            saved = self.storage.save_benchmark_run(
                map_kind=map_kind,
                width=width,
                height=height,
                seed=seed,
                engine=self.bridge.engine_name,
                optimal_cost=optimal_cost,
                results=results,
            )
            run_id = int(saved["id"])

        return {
            "run_id": run_id,
            "engine": self.bridge.engine_name,
            "optimal_cost": round(optimal_cost, 4),
            "results": results,
        }

    def solve_mapf(
        self,
        *,
        grid: list[int],
        width: int,
        height: int,
        starts: list[tuple[int, int]],
        goals: list[tuple[int, int]],
        max_time: int = 160,
    ) -> dict[str, Any]:
        res = self.bridge.solve_mapf(grid, width, height, starts, goals, max_time=max_time)
        res["engine"] = self.bridge.engine_name
        return res

    def seed_demo(self) -> dict[str, Any]:
        generated = self.generate_map(
            width=48,
            height=48,
            kind="open_obstacles",
            seed=42,
            density=0.22,
        )
        grid = generated["grid"]
        comparison = self.compare(
            grid=grid,
            width=48,
            height=48,
            start=(1, 1),
            goal=(46, 46),
            algorithms=[
                "dijkstra",
                "astar",
                "bidir_astar",
                "jps",
                "theta_star",
                "gbfs",
                "ara_star",
            ],
            heuristic="octile",
            allow_diag=True,
            weight=2.5,
            record_trace=True,
            map_kind="open_obstacles",
            seed=42,
            persist=True,
        )

        wh_grid = self.bridge.generate_map(24, 24, kind="warehouse", seed=11, density=0.2)
        starts = [(1, 3), (1, 8), (1, 13), (22, 3), (22, 8), (22, 13)]
        goals = [(22, 13), (22, 8), (22, 3), (1, 13), (1, 8), (1, 3)]
        for x, y in [*starts, *goals]:
            wh_grid[y * 24 + x] = 1
        mapf = self.solve_mapf(
            grid=wh_grid,
            width=24,
            height=24,
            starts=starts,
            goals=goals,
            max_time=120,
        )

        return {
            "map": generated,
            "comparison": comparison,
            "mapf_demo": mapf,
        }
