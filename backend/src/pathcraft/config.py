from __future__ import annotations

import os
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[3]
DEFAULT_DB_PATH = Path(os.getenv("PATHCRAFT_DB_PATH", str(REPO_ROOT / "pathcraft.db")))
DEFAULT_SCHEMA_PATH = Path(
    os.getenv("PATHCRAFT_SCHEMA_PATH", str(REPO_ROOT / "sql" / "schema.sql"))
)
DEFAULT_NATIVE_LIB = Path(
    os.getenv(
        "PATHCRAFT_NATIVE_LIB",
        str(REPO_ROOT / "engine-cpp" / "build" / "libpathcraft_core.so"),
    )
)
DEFAULT_FRONTEND_DIST = Path(
    os.getenv("PATHCRAFT_FRONTEND_DIST", str(REPO_ROOT / "frontend" / "dist"))
)

SUPPORTED_ALGORITHMS = (
    "astar",
    "dijkstra",
    "gbfs",
    "bidir_astar",
    "jps",
    "theta_star",
    "ida_star",
    "ara_star",
)

OPTIMAL_ALGORITHMS = ("dijkstra", "astar", "bidir_astar", "jps", "ara_star")

SUPPORTED_HEURISTICS = ("octile", "manhattan", "euclidean", "chebyshev")

SUPPORTED_MAPS = ("open_obstacles", "maze", "terrain", "warehouse", "rooms")
