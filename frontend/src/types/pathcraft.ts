export type AlgorithmName =
  | "astar"
  | "dijkstra"
  | "gbfs"
  | "bidir_astar"
  | "jps"
  | "theta_star"
  | "ida_star"
  | "ara_star";

export type HeuristicName = "octile" | "manhattan" | "euclidean" | "chebyshev";
export type MapKind = "open_obstacles" | "maze" | "terrain" | "warehouse" | "rooms";
export type BrushTool = "wall" | "mud" | "swamp" | "erase" | "start" | "goal";

export type Coord = [number, number];

export interface AnytimeStep {
  epsilon: number;
  cost: number;
  expanded: number;
  elapsed_us: number;
}

export interface SolveResult {
  algorithm: AlgorithmName;
  heuristic: HeuristicName;
  found: boolean;
  capped: boolean;
  cost: number;
  optimality_ratio?: number;
  expanded: number;
  generated: number;
  elapsed_us: number;
  path: Coord[];
  visited: Coord[];
  anytime_steps: AnytimeStep[];
}

export interface MapResponse {
  width: number;
  height: number;
  kind: MapKind;
  seed: number;
  density: number;
  engine: string;
  start: Coord;
  goal: Coord;
  grid: number[];
}

export interface CompareResponse {
  run_id: number | null;
  engine: string;
  optimal_cost: number;
  results: SolveResult[];
}

export interface MapfResponse {
  solved: boolean;
  collision_free: boolean;
  makespan: number;
  sum_of_costs: number;
  elapsed_us: number;
  engine: string;
  trajectories: Coord[][];
}

export interface HealthResponse {
  status: string;
  version: string;
  engine: string;
  core_version: string;
}

export interface BenchmarkRunSummary {
  id: number;
  map_kind: string;
  width: number;
  height: number;
  seed: number;
  engine: string;
  optimal_cost: number;
  created_at: string;
}

export const ALGO_COLORS: Record<AlgorithmName, string> = {
  astar: "#38bdf8",
  dijkstra: "#94a3b8",
  gbfs: "#f59e0b",
  bidir_astar: "#a78bfa",
  jps: "#22c55e",
  theta_star: "#f43f5e",
  ida_star: "#fb923c",
  ara_star: "#2dd4bf",
};
