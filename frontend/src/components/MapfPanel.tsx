import { useEffect, useRef, useState } from "react";
import { generateMap, solveMapf } from "../api/client";
import type { Coord, MapfResponse } from "../types/pathcraft";

const AGENT_COLORS = [
  "#38bdf8",
  "#22c55e",
  "#f43f5e",
  "#f59e0b",
  "#a78bfa",
  "#2dd4bf",
  "#fb923c",
  "#e879f9",
  "#84cc16",
  "#facc15",
];

function buildCrossingScenario(size: number, count: number): { starts: Coord[]; goals: Coord[] } {
  const half = Math.max(1, Math.floor(count / 2));
  const ys: number[] = [];
  for (let i = 0; i < half; i++) {
    const y = 3 + i * 5;
    if (y < size - 2) ys.push(y);
  }
  const starts: Coord[] = [];
  const goals: Coord[] = [];
  for (let i = 0; i < ys.length; i++) {
    starts.push([1, ys[i]]);
    goals.push([size - 2, ys[ys.length - 1 - i]]);
  }
  for (let i = 0; i < ys.length && starts.length < count; i++) {
    starts.push([size - 2, ys[i]]);
    goals.push([1, ys[ys.length - 1 - i]]);
  }
  return { starts, goals };
}

export function MapfPanel() {
  const size = 24;
  const [agents, setAgents] = useState(6);
  const [grid, setGrid] = useState<number[]>([]);
  const [result, setResult] = useState<MapfResponse | null>(null);
  const [tick, setTick] = useState(0);
  const [playing, setPlaying] = useState(false);
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState<string | null>(null);
  const canvasRef = useRef<HTMLCanvasElement | null>(null);

  async function runScenario(count: number) {
    setBusy(true);
    setError(null);
    setPlaying(false);
    try {
      const mp = await generateMap({
        width: size,
        height: size,
        kind: "warehouse",
        seed: 11,
        density: 0.2,
      });
      const { starts, goals } = buildCrossingScenario(size, count);
      const nextGrid = [...mp.grid];
      for (const [x, y] of [...starts, ...goals]) {
        nextGrid[y * size + x] = 1;
      }
      setGrid(nextGrid);
      const solved = await solveMapf({
        grid: nextGrid,
        width: size,
        height: size,
        starts,
        goals,
        max_time: 140,
      });
      setResult(solved);
      setTick(0);
      if (solved.solved) {
        setPlaying(true);
      }
    } catch (err) {
      setError(err instanceof Error ? err.message : "MAPF solve failed");
    } finally {
      setBusy(false);
    }
  }

  useEffect(() => {
    void runScenario(agents);
  }, []);

  useEffect(() => {
    if (!playing || !result || !result.solved) return;
    const id = window.setInterval(() => {
      setTick((t) => {
        if (t >= result.makespan) {
          setPlaying(false);
          return result.makespan;
        }
        return t + 1;
      });
    }, 240);
    return () => window.clearInterval(id);
  }, [playing, result]);

  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas || grid.length === 0) return;
    const ctx = canvas.getContext("2d");
    if (!ctx) return;

    const cellPx = 22;
    const dim = size * cellPx;
    const dpr = window.devicePixelRatio || 1;
    canvas.width = dim * dpr;
    canvas.height = dim * dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

    for (let y = 0; y < size; y++) {
      for (let x = 0; x < size; x++) {
        ctx.fillStyle = grid[y * size + x] === 0 ? "#1e293b" : "#0b1120";
        ctx.fillRect(x * cellPx, y * cellPx, cellPx, cellPx);
      }
    }

    ctx.strokeStyle = "rgba(148, 163, 184, 0.08)";
    ctx.beginPath();
    for (let i = 0; i <= size; i++) {
      ctx.moveTo(i * cellPx + 0.5, 0);
      ctx.lineTo(i * cellPx + 0.5, dim);
      ctx.moveTo(0, i * cellPx + 0.5);
      ctx.lineTo(dim, i * cellPx + 0.5);
    }
    ctx.stroke();

    if (result && result.solved) {
      result.trajectories.forEach((traj, idx) => {
        const color = AGENT_COLORS[idx % AGENT_COLORS.length];
        ctx.strokeStyle = color;
        ctx.globalAlpha = 0.45;
        ctx.lineWidth = 2.5;
        ctx.beginPath();
        traj.forEach(([x, y], step) => {
          if (step === 0) ctx.moveTo((x + 0.5) * cellPx, (y + 0.5) * cellPx);
          else ctx.lineTo((x + 0.5) * cellPx, (y + 0.5) * cellPx);
        });
        ctx.stroke();
        ctx.globalAlpha = 1;

        const [gx, gy] = traj[traj.length - 1];
        ctx.strokeStyle = color;
        ctx.lineWidth = 2;
        ctx.strokeRect(gx * cellPx + 4, gy * cellPx + 4, cellPx - 8, cellPx - 8);

        const pos = traj[Math.min(tick, traj.length - 1)];
        ctx.fillStyle = color;
        ctx.beginPath();
        ctx.arc((pos[0] + 0.5) * cellPx, (pos[1] + 0.5) * cellPx, cellPx * 0.34, 0, Math.PI * 2);
        ctx.fill();
        ctx.fillStyle = "#06101c";
        ctx.font = "bold 10px ui-monospace, monospace";
        ctx.textAlign = "center";
        ctx.textBaseline = "middle";
        ctx.fillText(String(idx + 1), (pos[0] + 0.5) * cellPx, (pos[1] + 0.5) * cellPx + 0.5);
      });
    }
  }, [grid, result, tick]);

  return (
    <div className="mapf-layout">
      <div className="panel canvas-wrap">
        <canvas ref={canvasRef} style={{ width: "528px", maxWidth: "100%", height: "auto" }} className="grid-canvas" />
      </div>
      <div className="panel stack">
        <div className="panel-head">
          <h2>Multi-Agent Warehouse (Space-Time A*)</h2>
          {result && (
            <span className={result.collision_free ? "badge badge-ok" : "badge badge-err"}>
              {result.collision_free ? "collision-free" : "unsolved"}
            </span>
          )}
        </div>
        <label className="field">
          <span>Agents ({agents})</span>
          <input
            type="range"
            min={2}
            max={8}
            step={2}
            value={agents}
            onChange={(e) => setAgents(Number(e.target.value))}
          />
        </label>
        <div className="actions-left">
          <button type="button" className="btn-primary" disabled={busy} onClick={() => void runScenario(agents)}>
            {busy ? "Solving..." : "Solve MAPF"}
          </button>
          <button
            type="button"
            className="btn-secondary"
            disabled={!result || !result.solved}
            onClick={() => {
              if (result && tick >= result.makespan) setTick(0);
              setPlaying((p) => !p);
            }}
          >
            {playing ? "Pause" : "Play"}
          </button>
        </div>
        {result && result.solved && (
          <>
            <label className="field">
              <span>
                Tick {tick} / {result.makespan}
              </span>
              <input
                type="range"
                min={0}
                max={result.makespan}
                value={tick}
                onChange={(e) => {
                  setPlaying(false);
                  setTick(Number(e.target.value));
                }}
              />
            </label>
            <div className="stats-grid">
              <div className="stat">
                <span>Makespan</span>
                <strong>{result.makespan}</strong>
              </div>
              <div className="stat">
                <span>Sum of Costs</span>
                <strong>{result.sum_of_costs}</strong>
              </div>
              <div className="stat">
                <span>Solve Time</span>
                <strong>{(result.elapsed_us / 1000).toFixed(2)} ms</strong>
              </div>
            </div>
          </>
        )}
        {error && <p className="error-text">{error}</p>}
      </div>
    </div>
  );
}
