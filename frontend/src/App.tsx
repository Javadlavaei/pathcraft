import { useEffect, useState } from "react";
import {
  compareAlgorithms,
  fetchHealth,
  generateMap,
  listRuns,
} from "./api/client";
import { ComparisonPanel } from "./components/ComparisonPanel";
import { GridCanvas } from "./components/GridCanvas";
import { MapfPanel } from "./components/MapfPanel";
import type {
  AlgorithmName,
  BenchmarkRunSummary,
  BrushTool,
  Coord,
  HealthResponse,
  HeuristicName,
  MapKind,
  SolveResult,
} from "./types/pathcraft";

const DEFAULT_ALGOS: AlgorithmName[] = [
  "dijkstra",
  "astar",
  "bidir_astar",
  "jps",
  "theta_star",
  "gbfs",
  "ara_star",
];

const BRUSHES: Array<{ id: BrushTool; label: string }> = [
  { id: "wall", label: "Wall" },
  { id: "mud", label: "Mud (4x)" },
  { id: "swamp", label: "Swamp (7x)" },
  { id: "erase", label: "Road (1x)" },
  { id: "start", label: "Start" },
  { id: "goal", label: "Goal" },
];

export function App() {
  const [tab, setTab] = useState<"single" | "mapf">("single");
  const [health, setHealth] = useState<HealthResponse | null>(null);
  const [mapKind, setMapKind] = useState<MapKind>("open_obstacles");
  const [gridSize, setGridSize] = useState(48);
  const [seed, setSeed] = useState(42);
  const [heuristic, setHeuristic] = useState<HeuristicName>("octile");
  const [allowDiag, setAllowDiag] = useState(true);
  const [weight, setWeight] = useState(2.5);
  const [brush, setBrush] = useState<BrushTool>("wall");

  const [grid, setGrid] = useState<number[]>([]);
  const [start, setStart] = useState<Coord>([1, 1]);
  const [goal, setGoal] = useState<Coord>([46, 46]);

  const [selectedAlgos, setSelectedAlgos] = useState<AlgorithmName[]>(DEFAULT_ALGOS);
  const [results, setResults] = useState<SolveResult[]>([]);
  const [optimalCost, setOptimalCost] = useState(0);
  const [activeAlgo, setActiveAlgo] = useState<string | null>("astar");
  const [stepLimit, setStepLimit] = useState(0);
  const [animating, setAnimating] = useState(false);
  const [runs, setRuns] = useState<BenchmarkRunSummary[]>([]);
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState<string | null>(null);

  const focusedVisitedLen =
    results.find((r) => r.algorithm === activeAlgo)?.visited.length ??
    results[0]?.visited.length ??
    0;

  async function loadAndRun(kind: MapKind, size: number, nextSeed: number) {
    setBusy(true);
    setError(null);
    setAnimating(false);
    try {
      const mp = await generateMap({
        width: size,
        height: size,
        kind,
        seed: nextSeed,
        density: 0.22,
      });
      setGrid(mp.grid);
      setStart(mp.start);
      setGoal(mp.goal);
      const algos =
        kind === "terrain"
          ? selectedAlgos.filter((a) => a !== "jps")
          : selectedAlgos;
      const cmp = await compareAlgorithms({
        grid: mp.grid,
        width: size,
        height: size,
        start: mp.start,
        goal: mp.goal,
        algorithms: algos.length > 0 ? algos : ["astar"],
        heuristic,
        allow_diag: allowDiag,
        weight,
        record_trace: true,
        map_kind: kind,
        seed: nextSeed,
        persist: true,
      });
      setResults(cmp.results);
      setOptimalCost(cmp.optimal_cost);
      const first = cmp.results.find((r) => r.algorithm === activeAlgo) ?? cmp.results[0];
      setActiveAlgo(first?.algorithm ?? null);
      setStepLimit(first?.visited.length ?? 0);
      setRuns(await listRuns());
    } catch (err) {
      setError(err instanceof Error ? err.message : "Request failed");
    } finally {
      setBusy(false);
    }
  }

  async function runCompareOnly() {
    if (grid.length === 0 || selectedAlgos.length === 0) return;
    setBusy(true);
    setError(null);
    setAnimating(false);
    try {
      const cmp = await compareAlgorithms({
        grid,
        width: gridSize,
        height: gridSize,
        start,
        goal,
        algorithms: selectedAlgos,
        heuristic,
        allow_diag: allowDiag,
        weight,
        record_trace: true,
        map_kind: mapKind,
        seed,
        persist: true,
      });
      setResults(cmp.results);
      setOptimalCost(cmp.optimal_cost);
      const first = cmp.results.find((r) => r.algorithm === activeAlgo) ?? cmp.results[0];
      setActiveAlgo(first?.algorithm ?? null);
      setStepLimit(first?.visited.length ?? 0);
      setRuns(await listRuns());
    } catch (err) {
      setError(err instanceof Error ? err.message : "Compare failed");
    } finally {
      setBusy(false);
    }
  }

  useEffect(() => {
    void (async () => {
      try {
        setHealth(await fetchHealth());
        await loadAndRun(mapKind, gridSize, seed);
      } catch (err) {
        setError(err instanceof Error ? err.message : "Failed to initialize");
      }
    })();
  }, []);

  useEffect(() => {
    if (!animating) return;
    const step = Math.max(4, Math.ceil(focusedVisitedLen / 90));
    const id = window.setInterval(() => {
      setStepLimit((cur) => {
        if (cur + step >= focusedVisitedLen) {
          setAnimating(false);
          return focusedVisitedLen;
        }
        return cur + step;
      });
    }, 24);
    return () => window.clearInterval(id);
  }, [animating, focusedVisitedLen]);

  function handleCellEdit(x: number, y: number) {
    if (brush === "start") {
      if (grid[y * gridSize + x] !== 0) setStart([x, y]);
      return;
    }
    if (brush === "goal") {
      if (grid[y * gridSize + x] !== 0) setGoal([x, y]);
      return;
    }
    if ((x === start[0] && y === start[1]) || (x === goal[0] && y === goal[1])) return;
    const val = brush === "wall" ? 0 : brush === "mud" ? 4 : brush === "swamp" ? 7 : 1;
    setGrid((prev) => {
      const next = [...prev];
      next[y * gridSize + x] = val;
      return next;
    });
  }

  function handleToggleAlgo(algo: AlgorithmName) {
    setSelectedAlgos((prev) =>
      prev.includes(algo) ? prev.filter((a) => a !== algo) : [...prev, algo],
    );
  }

  return (
    <div className="shell">
      <header className="topbar">
        <div>
          <h1>pathcraft</h1>
          <p className="muted small">
            AI heuristic search, anytime planning, and multi-agent routing studio
          </p>
        </div>
        <div className="topbar-meta">
          {health && (
            <span className="badge engine-pill">
              engine: {health.engine} ({health.core_version})
            </span>
          )}
          <button
            type="button"
            className={tab === "single" ? "pill active" : "pill"}
            onClick={() => setTab("single")}
          >
            Search &amp; Compare
          </button>
          <button
            type="button"
            className={tab === "mapf" ? "pill active" : "pill"}
            onClick={() => setTab("mapf")}
          >
            Multi-Agent (MAPF)
          </button>
        </div>
      </header>

      {error && <div className="banner-error">{error}</div>}

      {tab === "mapf" ? (
        <MapfPanel />
      ) : (
        <main className="layout">
          <section className="stack">
            <div className="panel controls-bar">
              <label className="mini-field">
                <span>Map</span>
                <select
                  value={mapKind}
                  onChange={(e) => setMapKind(e.target.value as MapKind)}
                >
                  <option value="open_obstacles">open_obstacles</option>
                  <option value="maze">maze</option>
                  <option value="terrain">terrain (weighted)</option>
                  <option value="warehouse">warehouse</option>
                  <option value="rooms">rooms</option>
                </select>
              </label>
              <label className="mini-field">
                <span>Size</span>
                <select
                  value={gridSize}
                  onChange={(e) => setGridSize(Number(e.target.value))}
                >
                  <option value={32}>32x32</option>
                  <option value={48}>48x48</option>
                  <option value={64}>64x64</option>
                </select>
              </label>
              <label className="mini-field">
                <span>Heuristic</span>
                <select
                  value={heuristic}
                  onChange={(e) => setHeuristic(e.target.value as HeuristicName)}
                >
                  <option value="octile">octile</option>
                  <option value="manhattan">manhattan</option>
                  <option value="euclidean">euclidean</option>
                  <option value="chebyshev">chebyshev</option>
                </select>
              </label>
              <label className="mini-field">
                <span>Weight ({weight.toFixed(1)})</span>
                <input
                  type="number"
                  min={1}
                  max={5}
                  step={0.5}
                  value={weight}
                  onChange={(e) => setWeight(Number(e.target.value))}
                />
              </label>
              <label className="check-inline">
                <input
                  type="checkbox"
                  checked={allowDiag}
                  onChange={(e) => setAllowDiag(e.target.checked)}
                />
                <span>8-way</span>
              </label>
              <button
                type="button"
                className="btn-secondary"
                disabled={busy}
                onClick={() => {
                  const next = seed + 1;
                  setSeed(next);
                  void loadAndRun(mapKind, gridSize, next);
                }}
              >
                New Map
              </button>
              <button
                type="button"
                className="btn-primary"
                disabled={busy}
                onClick={() => void runCompareOnly()}
              >
                {busy ? "Running..." : "Compare"}
              </button>
            </div>

            <div className="panel canvas-card">
              <div className="brush-bar">
                {BRUSHES.map((b) => (
                  <button
                    key={b.id}
                    type="button"
                    className={brush === b.id ? "pill active" : "pill"}
                    onClick={() => setBrush(b.id)}
                  >
                    {b.label}
                  </button>
                ))}
                <button
                  type="button"
                  className="btn-secondary btn-sm"
                  disabled={focusedVisitedLen === 0}
                  onClick={() => {
                    if (stepLimit >= focusedVisitedLen) setStepLimit(0);
                    setAnimating((a) => !a);
                  }}
                >
                  {animating ? "Pause Trace" : "Animate Trace"}
                </button>
              </div>
              {grid.length > 0 && (
                <GridCanvas
                  grid={grid}
                  width={gridSize}
                  height={gridSize}
                  start={start}
                  goal={goal}
                  results={results}
                  activeAlgo={activeAlgo}
                  stepLimit={stepLimit}
                  brush={brush}
                  onCellEdit={handleCellEdit}
                />
              )}
              {focusedVisitedLen > 0 && (
                <div className="trace-slider">
                  <span className="small muted mono">
                    Visited trace ({activeAlgo}): {stepLimit}/{focusedVisitedLen}
                  </span>
                  <input
                    type="range"
                    min={0}
                    max={focusedVisitedLen}
                    value={Math.min(stepLimit, focusedVisitedLen)}
                    onChange={(e) => {
                      setAnimating(false);
                      setStepLimit(Number(e.target.value));
                    }}
                  />
                </div>
              )}
            </div>
          </section>

          <aside className="stack">
            <ComparisonPanel
              selected={selectedAlgos}
              onToggle={handleToggleAlgo}
              results={results}
              activeAlgo={activeAlgo}
              onSelectActive={(algo) => {
                setActiveAlgo(algo);
                const found = results.find((r) => r.algorithm === algo);
                setStepLimit(found?.visited.length ?? 0);
                setAnimating(false);
              }}
              optimalCost={optimalCost}
            />
            <div className="panel">
              <div className="panel-head">
                <h2>Persisted Runs ({runs.length})</h2>
              </div>
              {runs.length === 0 ? (
                <p className="muted small">No runs recorded yet.</p>
              ) : (
                <ul className="run-list">
                  {runs.slice(0, 6).map((r) => (
                    <li key={r.id} className="mono small">
                      #{r.id} {r.map_kind} {r.width}x{r.height} (seed {r.seed}) — opt{" "}
                      {r.optimal_cost.toFixed(2)}
                    </li>
                  ))}
                </ul>
              )}
            </div>
          </aside>
        </main>
      )}
    </div>
  );
}
