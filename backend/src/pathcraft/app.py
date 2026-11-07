from __future__ import annotations

from pathlib import Path
from typing import Literal

from fastapi import FastAPI, HTTPException, Query
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field

from pathcraft import __version__
from pathcraft.config import DEFAULT_FRONTEND_DIST
from pathcraft.native_bridge import NativePathcraftBridge
from pathcraft.service import PathcraftService
from pathcraft.storage import BenchmarkStorage

MapKind = Literal["open_obstacles", "maze", "terrain", "warehouse", "rooms"]
AlgorithmName = Literal[
    "astar",
    "dijkstra",
    "gbfs",
    "bidir_astar",
    "jps",
    "theta_star",
    "ida_star",
    "ara_star",
]
HeuristicName = Literal["octile", "manhattan", "euclidean", "chebyshev"]


class MapGenerateRequest(BaseModel):
    width: int = Field(default=48, ge=8, le=256)
    height: int = Field(default=48, ge=8, le=256)
    kind: MapKind = "open_obstacles"
    seed: int = Field(default=42, ge=0)
    density: float = Field(default=0.22, ge=0.0, le=0.45)


class SolveRequest(BaseModel):
    grid: list[int]
    width: int = Field(..., ge=5, le=256)
    height: int = Field(..., ge=5, le=256)
    start: tuple[int, int]
    goal: tuple[int, int]
    algorithm: AlgorithmName = "astar"
    heuristic: HeuristicName = "octile"
    allow_diag: bool = True
    weight: float = Field(default=1.0, ge=0.0, le=10.0)
    record_trace: bool = True


class CompareRequest(BaseModel):
    grid: list[int]
    width: int = Field(..., ge=5, le=256)
    height: int = Field(..., ge=5, le=256)
    start: tuple[int, int]
    goal: tuple[int, int]
    algorithms: list[AlgorithmName] = Field(
        default_factory=lambda: ["dijkstra", "astar", "bidir_astar", "jps", "theta_star", "gbfs"]
    )
    heuristic: HeuristicName = "octile"
    allow_diag: bool = True
    weight: float = Field(default=2.5, ge=1.0, le=10.0)
    record_trace: bool = True
    map_kind: str = "custom"
    seed: int = 0
    persist: bool = True


class MapfRequest(BaseModel):
    grid: list[int]
    width: int = Field(..., ge=5, le=128)
    height: int = Field(..., ge=5, le=128)
    starts: list[tuple[int, int]]
    goals: list[tuple[int, int]]
    max_time: int = Field(default=160, ge=10, le=400)


def create_app(
    *,
    db_path: Path | None = None,
    frontend_dist: Path | None = None,
) -> FastAPI:
    app = FastAPI(title="pathcraft API", version=__version__)
    app.add_middleware(
        CORSMiddleware,
        allow_origins=["*"],
        allow_credentials=False,
        allow_methods=["*"],
        allow_headers=["*"],
    )

    bridge = NativePathcraftBridge()
    storage = BenchmarkStorage(db_path=db_path)
    service = PathcraftService(bridge=bridge, storage=storage)
    dist_dir = frontend_dist or DEFAULT_FRONTEND_DIST

    @app.get("/health")
    def health() -> dict[str, object]:
        return {
            "status": "ok",
            "version": __version__,
            "engine": bridge.engine_name,
            "core_version": bridge.core_version,
        }

    @app.post("/api/v1/maps/generate")
    def generate_map(payload: MapGenerateRequest) -> dict[str, object]:
        return service.generate_map(
            width=payload.width,
            height=payload.height,
            kind=payload.kind,
            seed=payload.seed,
            density=payload.density,
        )

    @app.post("/api/v1/solve")
    def solve(payload: SolveRequest) -> dict[str, object]:
        if len(payload.grid) != payload.width * payload.height:
            raise HTTPException(status_code=400, detail="Grid length does not match width*height")
        return service.solve(
            grid=payload.grid,
            width=payload.width,
            height=payload.height,
            start=payload.start,
            goal=payload.goal,
            algorithm=payload.algorithm,
            heuristic=payload.heuristic,
            allow_diag=payload.allow_diag,
            weight=payload.weight,
            record_trace=payload.record_trace,
        )

    @app.post("/api/v1/compare")
    def compare(payload: CompareRequest) -> dict[str, object]:
        if len(payload.grid) != payload.width * payload.height:
            raise HTTPException(status_code=400, detail="Grid length does not match width*height")
        if not payload.algorithms:
            raise HTTPException(status_code=400, detail="At least one algorithm is required")
        return service.compare(
            grid=payload.grid,
            width=payload.width,
            height=payload.height,
            start=payload.start,
            goal=payload.goal,
            algorithms=list(payload.algorithms),
            heuristic=payload.heuristic,
            allow_diag=payload.allow_diag,
            weight=payload.weight,
            record_trace=payload.record_trace,
            map_kind=payload.map_kind,
            seed=payload.seed,
            persist=payload.persist,
        )

    @app.post("/api/v1/mapf/solve")
    def solve_mapf(payload: MapfRequest) -> dict[str, object]:
        if len(payload.grid) != payload.width * payload.height:
            raise HTTPException(status_code=400, detail="Grid length does not match width*height")
        if len(payload.starts) == 0 or len(payload.starts) != len(payload.goals):
            raise HTTPException(status_code=400, detail="starts and goals must be equal non-empty")
        return service.solve_mapf(
            grid=payload.grid,
            width=payload.width,
            height=payload.height,
            starts=payload.starts,
            goals=payload.goals,
            max_time=payload.max_time,
        )

    @app.get("/api/v1/runs")
    def list_runs(limit: int = Query(default=30, ge=1, le=200)) -> dict[str, object]:
        return {"runs": storage.list_runs(limit=limit)}

    @app.get("/api/v1/runs/{run_id}")
    def get_run(run_id: int) -> dict[str, object]:
        run = storage.get_run(run_id)
        if run is None:
            raise HTTPException(status_code=404, detail="Benchmark run not found")
        return run

    @app.post("/api/v1/demo/seed")
    def seed_demo() -> dict[str, object]:
        return service.seed_demo()

    if dist_dir.exists():
        assets_dir = dist_dir / "assets"
        if assets_dir.exists():
            app.mount("/assets", StaticFiles(directory=str(assets_dir)), name="assets")

        @app.get("/", include_in_schema=False)
        def serve_index() -> FileResponse:
            return FileResponse(str(dist_dir / "index.html"))

    return app


app = create_app()
