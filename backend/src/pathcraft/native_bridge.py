from __future__ import annotations

import ctypes
import heapq
import json
import math
import random
import time
from pathlib import Path
from typing import Any

from pathcraft.config import DEFAULT_NATIVE_LIB


def _py_heuristic(ax: int, ay: int, bx: int, by: int, name: str) -> float:
    dx = abs(ax - bx)
    dy = abs(ay - by)
    if name == "manhattan":
        return float(dx + dy)
    if name == "euclidean":
        return math.hypot(dx, dy)
    if name == "chebyshev":
        return float(max(dx, dy))
    return (math.sqrt(2.0) - 1.0) * min(dx, dy) + max(dx, dy)


def _py_generate_map(width: int, height: int, kind: str, seed: int, density: float) -> list[int]:
    rng = random.Random(seed)
    grid = [1] * (width * height)
    if kind == "warehouse":
        for y in range(2, height - 2):
            if y % 5 in (0, 1):
                for x in range(2, width - 2):
                    if x % 7 not in (0, 6):
                        grid[y * width + x] = 0
    else:
        prob = max(0.0, min(0.45, density)) * 0.65
        for i in range(width * height):
            if rng.random() < prob:
                grid[i] = 0
    grid[width + 1] = 1
    grid[(height - 2) * width + (width - 2)] = 1
    return grid


def _py_solve_grid(
    grid: list[int],
    width: int,
    height: int,
    sx: int,
    sy: int,
    gx: int,
    gy: int,
    algo: str,
    heuristic: str,
    allow_diag: bool,
    weight: float,
    record_trace: bool,
) -> dict[str, Any]:
    t0 = time.perf_counter()
    if grid[sy * width + sx] == 0 or grid[gy * width + gx] == 0:
        return {
            "algorithm": algo,
            "heuristic": heuristic,
            "found": False,
            "capped": False,
            "cost": 0.0,
            "expanded": 0,
            "generated": 0,
            "elapsed_us": (time.perf_counter() - t0) * 1e6,
            "path": [],
            "visited": [],
            "anytime_steps": [],
        }

    dirs = [(1, 0), (-1, 0), (0, 1), (0, -1)]
    if allow_diag:
        dirs.extend([(1, 1), (1, -1), (-1, 1), (-1, -1)])

    is_dijkstra = algo == "dijkstra"
    is_gbfs = algo == "gbfs"
    w = 0.0 if is_dijkstra else max(1.0, weight)

    def h(x: int, y: int) -> float:
        return 0.0 if is_dijkstra else _py_heuristic(x, y, gx, gy, heuristic)

    sid = sy * width + sx
    gid = gy * width + gx
    g_score = {sid: 0.0}
    parent: dict[int, int] = {}
    closed: set[int] = set()
    visited: list[list[int]] = []
    pq: list[tuple[float, float, int]] = [(h(sx, sy) if is_gbfs else w * h(sx, sy), 0.0, sid)]
    expanded = 0
    generated = 1

    while pq:
        _, _, cur = heapq.heappop(pq)
        if cur in closed:
            continue
        closed.add(cur)
        expanded += 1
        cx, cy = cur % width, cur // width
        if record_trace:
            visited.append([cx, cy])
        if cur == gid:
            path = []
            node: int | None = gid
            while node is not None:
                path.append([node % width, node // width])
                node = parent.get(node)
            path.reverse()
            return {
                "algorithm": algo,
                "heuristic": heuristic,
                "found": True,
                "capped": False,
                "cost": round(g_score[gid], 4),
                "expanded": expanded,
                "generated": generated,
                "elapsed_us": round((time.perf_counter() - t0) * 1e6, 2),
                "path": path,
                "visited": visited,
                "anytime_steps": [],
            }
        for dx, dy in dirs:
            nx, ny = cx + dx, cy + dy
            if not (0 <= nx < width and 0 <= ny < height):
                continue
            cell = grid[ny * width + nx]
            if cell == 0:
                continue
            if dx != 0 and dy != 0 and (
                grid[cy * width + (cx + dx)] == 0 or grid[(cy + dy) * width + cx] == 0
            ):
                continue
            nid = ny * width + nx
            if nid in closed:
                continue
            dist = math.sqrt(2.0) if (dx != 0 and dy != 0) else 1.0
            ng = g_score[cur] + dist * cell
            if ng + 1e-12 < g_score.get(nid, math.inf):
                g_score[nid] = ng
                parent[nid] = cur
                nh = h(nx, ny)
                nf = nh if is_gbfs else ng + w * nh
                heapq.heappush(pq, (nf, ng, nid))
                generated += 1

    return {
        "algorithm": algo,
        "heuristic": heuristic,
        "found": False,
        "capped": False,
        "cost": 0.0,
        "expanded": expanded,
        "generated": generated,
        "elapsed_us": round((time.perf_counter() - t0) * 1e6, 2),
        "path": [],
        "visited": visited,
        "anytime_steps": [],
    }


class NativePathcraftBridge:
    def __init__(self, lib_path: Path | None = None) -> None:
        self._lib_path = lib_path or DEFAULT_NATIVE_LIB
        self._lib: ctypes.CDLL | None = None
        self.core_version = "python-fallback"
        if self._lib_path.exists():
            try:
                lib = ctypes.CDLL(str(self._lib_path))
                lib.pc_core_version.restype = ctypes.c_char_p
                lib.pc_core_version.argtypes = []
                lib.pc_free_string.restype = None
                lib.pc_free_string.argtypes = [ctypes.c_void_p]
                lib.pc_generate_map.restype = ctypes.c_int
                lib.pc_generate_map.argtypes = [
                    ctypes.c_int,
                    ctypes.c_int,
                    ctypes.c_char_p,
                    ctypes.c_uint32,
                    ctypes.c_double,
                    ctypes.POINTER(ctypes.c_uint8),
                ]
                lib.pc_solve_grid_json.restype = ctypes.c_void_p
                lib.pc_solve_grid_json.argtypes = [
                    ctypes.POINTER(ctypes.c_uint8),
                    ctypes.c_int,
                    ctypes.c_int,
                    ctypes.c_int,
                    ctypes.c_int,
                    ctypes.c_int,
                    ctypes.c_int,
                    ctypes.c_char_p,
                    ctypes.c_char_p,
                    ctypes.c_int,
                    ctypes.c_double,
                    ctypes.c_int,
                ]
                lib.pc_solve_mapf_json.restype = ctypes.c_void_p
                lib.pc_solve_mapf_json.argtypes = [
                    ctypes.POINTER(ctypes.c_uint8),
                    ctypes.c_int,
                    ctypes.c_int,
                    ctypes.POINTER(ctypes.c_int),
                    ctypes.POINTER(ctypes.c_int),
                    ctypes.c_int,
                    ctypes.c_int,
                ]
                ver = lib.pc_core_version()
                self.core_version = ver.decode("utf-8") if ver else "unknown"
                self._lib = lib
            except OSError:
                self._lib = None

    @property
    def using_native(self) -> bool:
        return self._lib is not None

    @property
    def engine_name(self) -> str:
        return "cpp20" if self._lib is not None else "python-fallback"

    def generate_map(
        self,
        width: int,
        height: int,
        kind: str = "open_obstacles",
        seed: int = 42,
        density: float = 0.22,
    ) -> list[int]:
        if self._lib is None:
            return _py_generate_map(width, height, kind, seed, density)
        buf = (ctypes.c_uint8 * (width * height))()
        rc = int(
            self._lib.pc_generate_map(
                width,
                height,
                kind.encode("utf-8"),
                seed,
                density,
                buf,
            )
        )
        if rc != 0:
            raise RuntimeError(f"pc_generate_map failed with code {rc}")
        return list(buf)

    def solve_grid(
        self,
        grid: list[int],
        width: int,
        height: int,
        start: tuple[int, int],
        goal: tuple[int, int],
        *,
        algo: str = "astar",
        heuristic: str = "octile",
        allow_diag: bool = True,
        weight: float = 1.0,
        record_trace: bool = False,
    ) -> dict[str, Any]:
        if self._lib is None:
            return _py_solve_grid(
                grid,
                width,
                height,
                start[0],
                start[1],
                goal[0],
                goal[1],
                algo,
                heuristic,
                allow_diag,
                weight,
                record_trace,
            )
        arr = (ctypes.c_uint8 * len(grid))(*grid)
        ptr = self._lib.pc_solve_grid_json(
            arr,
            width,
            height,
            start[0],
            start[1],
            goal[0],
            goal[1],
            algo.encode("utf-8"),
            heuristic.encode("utf-8"),
            1 if allow_diag else 0,
            float(weight),
            1 if record_trace else 0,
        )
        if not ptr:
            raise RuntimeError("pc_solve_grid_json returned null pointer")
        try:
            raw = ctypes.string_at(ptr).decode("utf-8")
        finally:
            self._lib.pc_free_string(ptr)
        return json.loads(raw)

    def solve_mapf(
        self,
        grid: list[int],
        width: int,
        height: int,
        starts: list[tuple[int, int]],
        goals: list[tuple[int, int]],
        max_time: int = 160,
    ) -> dict[str, Any]:
        if self._lib is None:
            raise RuntimeError("MAPF solver requires native libpathcraft_core.so")
        num_agents = len(starts)
        arr = (ctypes.c_uint8 * len(grid))(*grid)
        s_flat = [v for p in starts for v in p]
        g_flat = [v for p in goals for v in p]
        s_arr = (ctypes.c_int * len(s_flat))(*s_flat)
        g_arr = (ctypes.c_int * len(g_flat))(*g_flat)
        ptr = self._lib.pc_solve_mapf_json(
            arr,
            width,
            height,
            s_arr,
            g_arr,
            num_agents,
            max_time,
        )
        if not ptr:
            raise RuntimeError("pc_solve_mapf_json returned null pointer")
        try:
            raw = ctypes.string_at(ptr).decode("utf-8")
        finally:
            self._lib.pc_free_string(ptr)
        return json.loads(raw)
