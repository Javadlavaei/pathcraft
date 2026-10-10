PRAGMA foreign_keys = ON;

CREATE TABLE IF NOT EXISTS benchmark_runs (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    map_kind TEXT NOT NULL,
    width INTEGER NOT NULL,
    height INTEGER NOT NULL,
    seed INTEGER NOT NULL,
    engine TEXT NOT NULL,
    optimal_cost REAL NOT NULL DEFAULT 0.0,
    created_at TEXT NOT NULL
);

CREATE TABLE IF NOT EXISTS algorithm_metrics (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    run_id INTEGER NOT NULL REFERENCES benchmark_runs(id) ON DELETE CASCADE,
    algorithm TEXT NOT NULL,
    heuristic TEXT NOT NULL,
    found INTEGER NOT NULL CHECK (found IN (0, 1)),
    cost REAL NOT NULL DEFAULT 0.0,
    optimality_ratio REAL NOT NULL DEFAULT 0.0,
    expanded INTEGER NOT NULL DEFAULT 0,
    generated INTEGER NOT NULL DEFAULT 0,
    elapsed_us REAL NOT NULL DEFAULT 0.0,
    path_len INTEGER NOT NULL DEFAULT 0
);

CREATE INDEX IF NOT EXISTS idx_algo_metrics_run_id ON algorithm_metrics(run_id);
CREATE INDEX IF NOT EXISTS idx_algo_metrics_algorithm ON algorithm_metrics(algorithm);
