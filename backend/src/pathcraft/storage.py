from __future__ import annotations

import sqlite3
from datetime import UTC, datetime
from pathlib import Path
from typing import Any

from pathcraft.config import DEFAULT_DB_PATH, DEFAULT_SCHEMA_PATH


def _utc_now() -> str:
    return datetime.now(UTC).isoformat()


class BenchmarkStorage:
    def __init__(
        self,
        db_path: Path | None = None,
        schema_path: Path | None = None,
    ) -> None:
        self.db_path = db_path or DEFAULT_DB_PATH
        self.schema_path = schema_path or DEFAULT_SCHEMA_PATH
        self.db_path.parent.mkdir(parents=True, exist_ok=True)
        self._init_db()

    def _connect(self) -> sqlite3.Connection:
        conn = sqlite3.connect(str(self.db_path))
        conn.row_factory = sqlite3.Row
        conn.execute("PRAGMA foreign_keys = ON;")
        conn.execute("PRAGMA journal_mode = WAL;")
        return conn

    def _init_db(self) -> None:
        schema = self.schema_path.read_text(encoding="utf-8")
        with self._connect() as conn:
            conn.executescript(schema)

    def save_benchmark_run(
        self,
        *,
        map_kind: str,
        width: int,
        height: int,
        seed: int,
        engine: str,
        optimal_cost: float,
        results: list[dict[str, Any]],
    ) -> dict[str, Any]:
        now = _utc_now()
        with self._connect() as conn:
            cur = conn.execute(
                """
                INSERT INTO benchmark_runs (
                    map_kind, width, height, seed, engine, optimal_cost, created_at
                ) VALUES (?, ?, ?, ?, ?, ?, ?)
                """,
                (map_kind, width, height, seed, engine, round(optimal_cost, 4), now),
            )
            run_id = int(cur.lastrowid)
            conn.executemany(
                """
                INSERT INTO algorithm_metrics (
                    run_id, algorithm, heuristic, found, cost,
                    optimality_ratio, expanded, generated, elapsed_us, path_len
                ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
                """,
                [
                    (
                        run_id,
                        str(r["algorithm"]),
                        str(r["heuristic"]),
                        1 if r["found"] else 0,
                        round(float(r["cost"]), 4),
                        round(float(r.get("optimality_ratio", 0.0)), 4),
                        int(r["expanded"]),
                        int(r["generated"]),
                        round(float(r["elapsed_us"]), 2),
                        len(r.get("path", [])),
                    )
                    for r in results
                ],
            )
        saved = self.get_run(run_id)
        if saved is None:
            raise RuntimeError(f"Failed to reload benchmark run {run_id}")
        return saved

    def list_runs(self, limit: int = 30) -> list[dict[str, Any]]:
        with self._connect() as conn:
            rows = conn.execute(
                "SELECT * FROM benchmark_runs ORDER BY id DESC LIMIT ?",
                (limit,),
            ).fetchall()
        return [dict(r) for r in rows]

    def get_run(self, run_id: int) -> dict[str, Any] | None:
        with self._connect() as conn:
            run = conn.execute(
                "SELECT * FROM benchmark_runs WHERE id = ?",
                (run_id,),
            ).fetchone()
            if run is None:
                return None
            metrics = conn.execute(
                """
                SELECT * FROM algorithm_metrics
                WHERE run_id = ?
                ORDER BY id ASC
                """,
                (run_id,),
            ).fetchall()
        payload = dict(run)
        payload["metrics"] = [
            {**dict(m), "found": bool(m["found"])}
            for m in metrics
        ]
        return payload
