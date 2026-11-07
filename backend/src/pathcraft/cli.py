from __future__ import annotations

import argparse
import json
import sys

from pathcraft.config import SUPPORTED_ALGORITHMS, SUPPORTED_HEURISTICS, SUPPORTED_MAPS
from pathcraft.native_bridge import NativePathcraftBridge


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="pathcraft",
        description="Polyglot AI pathfinding, anytime planning, and MAPF CLI",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    solve = sub.add_parser("solve", help="Solve a generated map with one algorithm")
    solve.add_argument("--map", dest="map_kind", choices=SUPPORTED_MAPS, default="open_obstacles")
    solve.add_argument("--size", type=int, default=48)
    solve.add_argument("--seed", type=int, default=42)
    solve.add_argument("--density", type=float, default=0.22)
    solve.add_argument("--algo", choices=SUPPORTED_ALGORITHMS, default="astar")
    solve.add_argument("--heuristic", choices=SUPPORTED_HEURISTICS, default="octile")
    solve.add_argument("--weight", type=float, default=1.0)
    solve.add_argument("--json", action="store_true")

    bench = sub.add_parser("bench", help="Benchmark multiple search algorithms head-to-head")
    bench.add_argument("--map", dest="map_kind", choices=SUPPORTED_MAPS, default="open_obstacles")
    bench.add_argument("--size", type=int, default=128)
    bench.add_argument("--seed", type=int, default=42)
    bench.add_argument("--density", type=float, default=0.22)
    bench.add_argument("--json", action="store_true")

    mapf = sub.add_parser("mapf", help="Run prioritized Space-Time A* on a warehouse grid")
    mapf.add_argument("--size", type=int, default=24)
    mapf.add_argument("--agents", type=int, default=6)
    mapf.add_argument("--seed", type=int, default=11)
    mapf.add_argument("--max-time", type=int, default=120)
    mapf.add_argument("--json", action="store_true")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = _build_parser().parse_args(argv)
    bridge = NativePathcraftBridge()

    if args.command == "solve":
        grid = bridge.generate_map(args.size, args.size, args.map_kind, args.seed, args.density)
        res = bridge.solve_grid(
            grid,
            args.size,
            args.size,
            (1, 1),
            (args.size - 2, args.size - 2),
            algo=args.algo,
            heuristic=args.heuristic,
            allow_diag=True,
            weight=args.weight,
            record_trace=False,
        )
        res["engine"] = bridge.engine_name
        if args.json:
            print(json.dumps(res, indent=2))
        else:
            print(
                f"[{bridge.engine_name}] {res['algorithm']} found={res['found']} "
                f"cost={res['cost']:.2f} expanded={res['expanded']} "
                f"elapsed_ms={res['elapsed_us'] / 1000.0:.3f}"
            )
        return 0 if res["found"] else 1

    if args.command == "bench":
        grid = bridge.generate_map(args.size, args.size, args.map_kind, args.seed, args.density)
        algos = ["dijkstra", "astar", "bidir_astar", "jps", "theta_star", "gbfs", "ara_star"]
        if args.map_kind == "terrain":
            algos = [a for a in algos if a != "jps"]
        rows = []
        for algo in algos:
            h = "euclidean" if algo == "theta_star" else "octile"
            w = 2.5 if algo == "ara_star" else 1.0
            res = bridge.solve_grid(
                grid,
                args.size,
                args.size,
                (1, 1),
                (args.size - 2, args.size - 2),
                algo=algo,
                heuristic=h,
                allow_diag=True,
                weight=w,
                record_trace=False,
            )
            rows.append(
                {
                    "algorithm": algo,
                    "found": res["found"],
                    "cost": res["cost"],
                    "expanded": res["expanded"],
                    "elapsed_ms": round(res["elapsed_us"] / 1000.0, 3),
                }
            )
        if args.json:
            print(json.dumps({"engine": bridge.engine_name, "results": rows}, indent=2))
        else:
            print(
                f"Benchmark {args.size}x{args.size} {args.map_kind} "
                f"[engine={bridge.engine_name}]"
            )
            for r in rows:
                print(
                    f"  {r['algorithm']:<12} found={r['found']} cost={r['cost']:>8.2f} "
                    f"expanded={r['expanded']:>7} time={r['elapsed_ms']:>7.3f} ms"
                )
        return 0

    if args.command == "mapf":
        size = max(16, args.size)
        grid = bridge.generate_map(size, size, "warehouse", args.seed, 0.2)
        half = max(1, args.agents // 2)
        starts: list[tuple[int, int]] = []
        goals: list[tuple[int, int]] = []
        rows_y = [3 + i * 5 for i in range(half) if 3 + i * 5 < size - 2]
        for y in rows_y:
            starts.append((1, y))
            goals.append((size - 2, rows_y[-1 - len(goals)] if rows_y else y))
        for y in rows_y:
            if len(starts) >= args.agents:
                break
            starts.append((size - 2, y))
            goals.append((1, rows_y[len(starts) - len(rows_y) - 1]))
        for x, y in [*starts, *goals]:
            grid[y * size + x] = 1
        res = bridge.solve_mapf(grid, size, size, starts, goals, max_time=args.max_time)
        res["engine"] = bridge.engine_name
        if args.json:
            print(json.dumps(res, indent=2))
        else:
            print(
                f"[{bridge.engine_name}] MAPF agents={len(starts)} solved={res['solved']} "
                f"collision_free={res['collision_free']} makespan={res['makespan']} "
                f"soc={res['sum_of_costs']} elapsed_ms={res['elapsed_us'] / 1000.0:.3f}"
            )
        return 0 if (res["solved"] and res["collision_free"]) else 1

    print(f"Unknown command: {args.command}", file=sys.stderr)
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
