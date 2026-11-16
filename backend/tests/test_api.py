from __future__ import annotations

from pathlib import Path

from fastapi.testclient import TestClient

from pathcraft.app import create_app


def _client(tmp_path: Path) -> TestClient:
    app = create_app(db_path=tmp_path / "test.db", frontend_dist=tmp_path / "no-dist")
    return TestClient(app)


def test_health_reports_cpp20_engine(tmp_path: Path) -> None:
    client = _client(tmp_path)
    resp = client.get("/health")
    assert resp.status_code == 200
    body = resp.json()
    assert body["status"] == "ok"
    assert body["engine"] == "cpp20"


def test_generate_solve_compare_and_history(tmp_path: Path) -> None:
    client = _client(tmp_path)
    gen = client.post(
        "/api/v1/maps/generate",
        json={"width": 32, "height": 32, "kind": "open_obstacles", "seed": 42, "density": 0.2},
    )
    assert gen.status_code == 200
    mp = gen.json()
    assert mp["engine"] == "cpp20"
    assert len(mp["grid"]) == 32 * 32

    solve = client.post(
        "/api/v1/solve",
        json={
            "grid": mp["grid"],
            "width": 32,
            "height": 32,
            "start": mp["start"],
            "goal": mp["goal"],
            "algorithm": "jps",
            "heuristic": "octile",
            "allow_diag": True,
            "weight": 1.0,
            "record_trace": True,
        },
    )
    assert solve.status_code == 200
    assert solve.json()["found"] is True

    cmp_resp = client.post(
        "/api/v1/compare",
        json={
            "grid": mp["grid"],
            "width": 32,
            "height": 32,
            "start": mp["start"],
            "goal": mp["goal"],
            "algorithms": ["dijkstra", "astar", "bidir_astar", "jps", "theta_star"],
            "heuristic": "octile",
            "allow_diag": True,
            "weight": 2.5,
            "record_trace": True,
            "map_kind": "open_obstacles",
            "seed": 42,
            "persist": True,
        },
    )
    assert cmp_resp.status_code == 200
    cmp_body = cmp_resp.json()
    assert cmp_body["run_id"] is not None
    assert cmp_body["engine"] == "cpp20"
    assert len(cmp_body["results"]) == 5

    runs = client.get("/api/v1/runs")
    assert runs.status_code == 200
    assert len(runs.json()["runs"]) == 1

    detail = client.get(f"/api/v1/runs/{cmp_body['run_id']}")
    assert detail.status_code == 200
    assert len(detail.json()["metrics"]) == 5
    assert client.get("/api/v1/runs/9999").status_code == 404


def test_mapf_and_demo_seed(tmp_path: Path) -> None:
    client = _client(tmp_path)
    demo = client.post("/api/v1/demo/seed")
    assert demo.status_code == 200
    body = demo.json()
    assert body["comparison"]["engine"] == "cpp20"
    assert body["mapf_demo"]["solved"] is True
    assert body["mapf_demo"]["collision_free"] is True

    bad = client.post(
        "/api/v1/mapf/solve",
        json={
            "grid": [1] * 25,
            "width": 5,
            "height": 5,
            "starts": [[0, 0]],
            "goals": [[4, 4], [3, 3]],
        },
    )
    assert bad.status_code == 400
