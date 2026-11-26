import type {
  AlgorithmName,
  BenchmarkRunSummary,
  CompareResponse,
  Coord,
  HealthResponse,
  HeuristicName,
  MapKind,
  MapResponse,
  MapfResponse,
} from "../types/pathcraft";

async function requestJson<T>(url: string, init?: RequestInit): Promise<T> {
  const res = await fetch(url, {
    headers: { "Content-Type": "application/json", ...(init?.headers ?? {}) },
    ...init,
  });
  if (!res.ok) {
    const text = await res.text();
    throw new Error(text || `HTTP ${res.status}`);
  }
  return (await res.json()) as T;
}

export function fetchHealth(): Promise<HealthResponse> {
  return requestJson<HealthResponse>("/health");
}

export function generateMap(payload: {
  width: number;
  height: number;
  kind: MapKind;
  seed: number;
  density: number;
}): Promise<MapResponse> {
  return requestJson<MapResponse>("/api/v1/maps/generate", {
    method: "POST",
    body: JSON.stringify(payload),
  });
}

export function compareAlgorithms(payload: {
  grid: number[];
  width: number;
  height: number;
  start: Coord;
  goal: Coord;
  algorithms: AlgorithmName[];
  heuristic: HeuristicName;
  allow_diag: boolean;
  weight: number;
  record_trace: boolean;
  map_kind: string;
  seed: number;
  persist: boolean;
}): Promise<CompareResponse> {
  return requestJson<CompareResponse>("/api/v1/compare", {
    method: "POST",
    body: JSON.stringify(payload),
  });
}

export function solveMapf(payload: {
  grid: number[];
  width: number;
  height: number;
  starts: Coord[];
  goals: Coord[];
  max_time: number;
}): Promise<MapfResponse> {
  return requestJson<MapfResponse>("/api/v1/mapf/solve", {
    method: "POST",
    body: JSON.stringify(payload),
  });
}

export async function listRuns(): Promise<BenchmarkRunSummary[]> {
  const data = await requestJson<{ runs: BenchmarkRunSummary[] }>("/api/v1/runs");
  return data.runs;
}
