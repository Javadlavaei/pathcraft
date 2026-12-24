# pathcraft

Pathfinding, anytime planning, and multi-agent routing workbench with a C++20 search core (`extern "C"` ABI), Python/FastAPI service and CLI, SQLite WAL run history, and an interactive React 18 + TypeScript HTML5 Canvas UI.

## Supported algorithms

| Algorithm | Optimal | Weighted Terrain | Key Property |
|-----------|---------|------------------|--------------|
| `dijkstra` | Yes | Yes | Uniform-cost baseline (`w = 0`) |
| `astar` | Yes (`w = 1`) | Yes | Configurable heuristic (`octile`, `manhattan`, `euclidean`, `chebyshev`) & weight |
| `gbfs` | No | Yes | Greedy Best-First Search (`f = h`), speed over optimality |
| `bidir_astar` | Yes | Yes | Exact bidirectional A* with directed backward edge costs |
| `jps` | Yes | Uniform only | Jump Point Search (Harabor & Grastien, no-corner-cutting variant) |
| `theta_star` | Any-angle | Uniform segments | Supercover Bresenham line-of-sight parent shortcutting |
| `ida_star` | Yes (uncapped) | Yes | Iterative Deepening A* with cycle avoidance and safety cap (`250k`) |
| `ara_star` | Anytime → Yes | Yes | Anytime Repairing A* recording epsilon/cost convergence steps |
| **MAPF** | Collision-free | Uniform | Prioritized Space-Time A* with reverse-BFS heuristics, vertex/edge reservations & verifier |

Procedural map generators: `open_obstacles`, `maze`, `terrain`, `warehouse`, and `rooms`.

## Grid & MAPF timings

Command: `make -C engine-cpp bench` (`g++ -O3 -std=c++20 -Wall -Wextra -Werror`)

### Uniform Obstacles (`256×256 open_obstacles`, seed `42`)

| Algorithm | Cost | Expanded | Elapsed (ms) |
|-----------|-----:|---------:|-------------:|
| `dijkstra` | 387.67 | 55,001 | 6.904 |
| `astar` | 387.67 | 12,747 | 3.403 |
| `bidir_astar` | 387.67 | 25,281 | 6.166 |
| `jps` | 387.67 | **5,698** | **1.705** |
| `theta_star` | **372.37** | 13,782 | 3.665 |
| `gbfs` | 413.14 | 349 | 0.086 |
| `ara_star` | 387.67 | 13,091 | 3.536 |

### Weighted Terrain (`256×256 terrain`, seed `7`)

| Algorithm | Cost | Expanded | Elapsed (ms) |
|-----------|-----:|---------:|-------------:|
| `dijkstra` | 685.85 | 61,721 | 8.716 |
| `astar` | 685.85 | 49,520 | 9.378 |
| `bidir_astar` | 685.85 | 102,443 | 20.301 |
| `gbfs` | 1283.84 | 267 | 0.069 |
| `theta_star` | **666.36** | 50,734 | 14.226 |
| `ara_star` | 685.85 | 82,202 | 17.801 |

### Multi-Agent Warehouse (`32×32 warehouse`, 10 crossing agents)

```text
solved=yes collision_free=yes makespan=49 sum_of_costs=450 elapsed_ms=4.584
```

## Getting started

```bash
# 1. Build, test, and benchmark the C++20 core
make -C engine-cpp lib test bench

# 2. Install backend dependencies and run checks
pip install -r backend/requirements.txt
ruff check backend/src backend/tests
PYTHONPATH=backend/src pytest -v backend/tests

# 3. Build the React + TypeScript Canvas studio
cd frontend
npm install --no-audit --no-fund
npx tsc --noEmit
npm run build
cd ..

# 4. Run the API + UI server
PYTHONPATH=backend/src uvicorn pathcraft.app:app --host 127.0.0.1 --port 8000
```

CLI examples:

```bash
PYTHONPATH=backend/src python3 -m pathcraft.cli solve --map open_obstacles --size 64 --algo jps
PYTHONPATH=backend/src python3 -m pathcraft.cli bench --map terrain --size 128
PYTHONPATH=backend/src python3 -m pathcraft.cli mapf --size 24 --agents 6
```

## Docker

```bash
docker compose up --build
```

## License

MIT
