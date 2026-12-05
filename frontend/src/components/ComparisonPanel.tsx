import {
  ALGO_COLORS,
  type AlgorithmName,
  type AnytimeStep,
  type SolveResult,
} from "../types/pathcraft";

interface ComparisonPanelProps {
  selected: AlgorithmName[];
  onToggle: (algo: AlgorithmName) => void;
  results: SolveResult[];
  activeAlgo: string | null;
  onSelectActive: (algo: string) => void;
  optimalCost: number;
}

const ALL_ALGOS: Array<{ id: AlgorithmName; label: string }> = [
  { id: "dijkstra", label: "Dijkstra" },
  { id: "astar", label: "A*" },
  { id: "bidir_astar", label: "Bidirectional A*" },
  { id: "jps", label: "JPS" },
  { id: "theta_star", label: "Theta* (Any-Angle)" },
  { id: "gbfs", label: "Greedy BFS" },
  { id: "ida_star", label: "IDA*" },
  { id: "ara_star", label: "ARA* (Anytime)" },
];

function AnytimeSparkline({ steps }: { steps: AnytimeStep[] }) {
  if (steps.length === 0) return null;
  const w = 280;
  const h = 76;
  const pad = 12;
  const costs = steps.map((s) => s.cost);
  const minC = Math.min(...costs);
  const maxC = Math.max(...costs);
  const span = Math.max(1e-3, maxC - minC);

  const pts = steps.map((s, idx) => {
    const x =
      steps.length === 1
        ? w / 2
        : pad + (idx / (steps.length - 1)) * (w - 2 * pad);
    const y = h - pad - ((s.cost - minC) / span) * (h - 2 * pad);
    return { x, y, step: s };
  });
  const polyline = pts.map((p) => `${p.x.toFixed(1)},${p.y.toFixed(1)}`).join(" ");

  return (
    <div className="spark-box">
      <div className="small muted">ARA* Anytime Convergence (epsilon vs cost)</div>
      <svg viewBox={`0 0 ${w} ${h}`} width="100%" height={h}>
        <polyline
          fill="none"
          stroke={ALGO_COLORS.ara_star}
          strokeWidth="2.5"
          points={polyline}
        />
        {pts.map((p, idx) => (
          <circle key={idx} cx={p.x} cy={p.y} r="3.5" fill={ALGO_COLORS.ara_star} />
        ))}
      </svg>
      <div className="spark-labels">
        {steps.map((s, idx) => (
          <span key={idx} className="mono small">
            e={s.epsilon.toFixed(1)}: {s.cost.toFixed(2)}
          </span>
        ))}
      </div>
    </div>
  );
}

export function ComparisonPanel({
  selected,
  onToggle,
  results,
  activeAlgo,
  onSelectActive,
  optimalCost,
}: ComparisonPanelProps) {
  const araResult = results.find((r) => r.algorithm === "ara_star");

  return (
    <div className="stack">
      <div className="panel">
        <div className="panel-head">
          <h2>Algorithms</h2>
          {optimalCost > 0 && (
            <span className="badge badge-info">Optimal: {optimalCost.toFixed(2)}</span>
          )}
        </div>
        <div className="algo-grid">
          {ALL_ALGOS.map((a) => {
            const checked = selected.includes(a.id);
            return (
              <label key={a.id} className={checked ? "algo-chip active" : "algo-chip"}>
                <input
                  type="checkbox"
                  checked={checked}
                  onChange={() => onToggle(a.id)}
                />
                <span className="swatch" style={{ background: ALGO_COLORS[a.id] }} />
                <span>{a.label}</span>
              </label>
            );
          })}
        </div>
      </div>

      <div className="panel">
        <div className="panel-head">
          <h2>Head-to-Head Metrics</h2>
        </div>
        {results.length === 0 ? (
          <p className="muted small">Run comparison to inspect costs, node expansions, and timing.</p>
        ) : (
          <div className="table-wrap">
            <table>
              <thead>
                <tr>
                  <th>Algorithm</th>
                  <th>Cost</th>
                  <th>Opt %</th>
                  <th>Expanded</th>
                  <th>Time</th>
                  <th>Pts</th>
                </tr>
              </thead>
              <tbody>
                {results.map((r) => {
                  const focused = r.algorithm === activeAlgo;
                  return (
                    <tr
                      key={r.algorithm}
                      className={focused ? "row-active" : ""}
                      onClick={() => onSelectActive(r.algorithm)}
                    >
                      <td>
                        <span className="swatch" style={{ background: ALGO_COLORS[r.algorithm] }} />{" "}
                        <span className="mono small">{r.algorithm}</span>
                        {r.capped && <span className="muted small"> (cap)</span>}
                      </td>
                      <td className="mono small">{r.found ? r.cost.toFixed(2) : "—"}</td>
                      <td className="mono small">
                        {r.found && r.optimality_ratio ? `${r.optimality_ratio.toFixed(1)}%` : "—"}
                      </td>
                      <td className="mono small">{r.expanded.toLocaleString()}</td>
                      <td className="mono small">{(r.elapsed_us / 1000).toFixed(3)} ms</td>
                      <td className="mono small">{r.path.length}</td>
                    </tr>
                  );
                })}
              </tbody>
            </table>
          </div>
        )}
        {araResult && araResult.anytime_steps.length > 0 && (
          <AnytimeSparkline steps={araResult.anytime_steps} />
        )}
      </div>
    </div>
  );
}
