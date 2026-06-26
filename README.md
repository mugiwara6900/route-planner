# Logistics Route Planner

A shortest-path and ETA engine over a **real city road network**.  
The road map is modelled as a weighted directed graph; **Dijkstra** and **A\*** are implemented from scratch with a heap-based priority queue, then benchmarked. Extended to **multi-stop delivery routing** — the travelling-salesman-style problem a delivery vehicle actually faces.

---

## Architecture

```
┌─────────────────────────────────────────────────────┐
│ DATA PREP  (Python, run once)                        │
│   OSMnx → download real road graph                   │
│   → nodes.csv (id, lat, lon)                         │
│   → edges.csv (u, v, length_metres)                  │
└───────────────────────────┬─────────────────────────┘
                            │  CSV files
                            ▼
┌─────────────────────────────────────────────────────┐
│ ENGINE  (C++17 — the DSA core)                       │
│   Graph  (adjacency list)                            │
│     ├─ Dijkstra        O((V+E) log V)                │
│     ├─ A*              heuristic-guided              │
│     └─ MultiStop       nearest-neighbour + 2-opt     │
└───────────────────────────┬─────────────────────────┘
                            │  PathResult
                            ▼
┌─────────────────────────────────────────────────────┐
│ INTERFACE                                            │
│   CLI: source/destination → route, cost, benchmark  │
│   Python folium map for the README screenshot        │
└─────────────────────────────────────────────────────┘
```

## Repository layout

```
route-planner/
├── data/
│   ├── prep_graph.py      # OSMnx → CSVs (run once)
│   ├── visualize.py       # folium route map
│   ├── nodes.csv          # generated (git-ignored)
│   └── edges.csv          # generated (git-ignored)
├── src/
│   ├── graph.hpp          # Graph class + CSV loader
│   ├── algorithms.hpp     # haversine · Dijkstra · A* · multi-stop
│   └── main.cpp           # CLI + benchmark harness
├── tests/
│   └── test_basic.cpp     # hand-verified correctness tests
├── CMakeLists.txt
└── README.md
```

---

## Quick start

### 1 — One-time data prep (Python)

```bash
pip install osmnx folium
python data/prep_graph.py
```

This downloads the road network for Kharagpur, West Bengal and writes
`data/nodes.csv` and `data/edges.csv`.

### 2 — Build the engine (C++)

```bash
# Single command
g++ -std=c++17 -O2 -Isrc src/main.cpp -o router

# Or with CMake
cmake -B build && cmake --build build
```

### 3 — Run

```bash
./router
```

Modes available:

| # | Mode | What it does |
|---|------|--------------|
| 1 | Point-to-point | Dijkstra vs A\* on one query |
| 2 | Multi-stop tour | Nearest-neighbour + 2-opt delivery tour |
| 3 | Benchmark | Average over N random pairs |

### 4 — Run tests

```bash
g++ -std=c++17 -O2 -Isrc tests/test_basic.cpp -o tests/test_runner
./tests/test_runner
```

All 15 assertions cover: direct edges, multi-hop paths, source == destination,
no-path (disconnected), Dijkstra/A\* cost agreement, multi-stop tour validity.

### 5 — Visualise a route

```bash
# Copy the node IDs from the router output, then:
python data/visualize.py <node_id_1> <node_id_2> ... <node_id_N>
# Opens route_map.html in your browser
```

---

## Benchmark results

Averaged over **100 random queries** on a real road network —
Kharagpur, West Bengal (2 150 nodes, 5 680 edges).

| Algorithm | Avg time (ms) | Avg nodes explored |
|-----------|:------------:|:-----------------:|
| Dijkstra  | 0.108 | 1 054 |
| A\*       | 0.078 | 360 |
| **A\* vs Dijkstra** | **28% faster** | **65.8% fewer nodes (2.9×)** |

Both algorithms return the **identical optimal path** — A\* just reaches
the goal with far less work thanks to the admissible haversine heuristic.

---

## Design decisions

**Adjacency list, not matrix** — The road network is sparse (~3–4 edges per node).
A list uses O(V+E) memory; a matrix would need O(V²) which is hundreds of MB
for a city graph.

**Why Dijkstra is optimal** — Road lengths are non-negative, so the greedy
settlement order (always expand the closest unsettled node) is correct.
Negative weights would require Bellman-Ford.

**Why A\* explores fewer nodes** — It adds a haversine heuristic `h(n)` to
the priority: `f(n) = g(n) + h(n)`. Because straight-line distance ≤ road
distance, `h` never overestimates (admissible), so the optimal path is
guaranteed while the search is steered toward the goal.

**Directed edges / one-way streets** — OSM edges are kept directed, so the
planner respects one-way streets automatically.

**TSP heuristic** — Visiting N stops optimally is NP-hard (TSP).
Nearest-neighbour gives a fast initial tour; 2-opt improves it by un-crossing
route segments. This is exactly what real delivery optimisers do at small scale.

---

## Interview Q&A (key answers)

| Q | A |
|---|---|
| Why a graph? | Road map *is* a graph — intersections = nodes, roads = weighted directed edges |
| Adjacency list or matrix? | List: sparse network, O(V+E) vs O(V²) |
| Dijkstra complexity? | O((V+E) log V) — log from heap push/pop |
| Why not BFS? | BFS counts hops, not distance; Dijkstra handles weighted edges |
| What makes the heuristic valid? | Admissible: straight-line ≤ road distance, so A\* can't be misled |
| What if heuristic overestimated? | A\* could return a suboptimal path — fast but wrong |
| How would this scale? | Bidirectional search, or precompute with Contraction Hierarchies / ALT |
| Multi-stop? | TSP is NP-hard; I use NN + 2-opt — near-optimal, not guaranteed |

---

## CV bullets

- Built a **C++ route-planning engine** over a real city road network (2 150 nodes, 5 680 directed edges) implementing **Dijkstra and A\*** from scratch with a heap-based priority queue and path reconstruction.
- Benchmarked A\* vs Dijkstra over 100 random queries: **65.8% fewer nodes explored** (1 054 → 360 avg), **0.108 ms → 0.078 ms** avg query time, via an admissible haversine heuristic.
- Extended to **multi-stop delivery routing** (TSP) using nearest-neighbour initialisation + 2-opt local search, producing near-optimal tours over an arbitrary number of stops.

---

## Connection to real logistics

This is the engine behind the Delhivery ETA problem — underestimated ETAs are
mispriced edge weights. A more accurate graph (with congestion as a weight
multiplier) would directly improve on-time prediction.
