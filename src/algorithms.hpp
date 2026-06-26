#pragma once
#include "graph.hpp"
#include <queue>
#include <limits>
#include <algorithm>
#include <cmath>
#include <vector>
#include <numeric>
#include <stdexcept>

// ─────────────────────────────────────────────────────────────────────────────
// Shared result type
// ─────────────────────────────────────────────────────────────────────────────

struct PathResult {
    std::vector<int> path;
    double cost          = std::numeric_limits<double>::infinity();
    int    nodesExplored = 0;
    bool   found         = false;
};

// ─────────────────────────────────────────────────────────────────────────────
// Haversine: straight-line distance in metres between two lat/lon points.
// Used as the A* admissible heuristic (road distance >= straight-line distance).
// ─────────────────────────────────────────────────────────────────────────────

inline double haversine(const NodeCoord& a, const NodeCoord& b) {
    constexpr double R    = 6'371'000.0;   // Earth radius in metres
    constexpr double DEG  = M_PI / 180.0;

    double lat1 = a.lat * DEG, lat2 = b.lat * DEG;
    double dlat = (b.lat - a.lat) * DEG;
    double dlon = (b.lon - a.lon) * DEG;

    double h = std::sin(dlat / 2) * std::sin(dlat / 2)
             + std::cos(lat1) * std::cos(lat2)
             * std::sin(dlon / 2) * std::sin(dlon / 2);

    return 2.0 * R * std::asin(std::sqrt(h));
}

// ─────────────────────────────────────────────────────────────────────────────
// Internal: rebuild path from predecessor array
// ─────────────────────────────────────────────────────────────────────────────

inline PathResult reconstruct(const std::vector<int>& prev,
                              int src, int dst, double cost, int explored) {
    PathResult r;
    r.nodesExplored = explored;

    if (dst < 0 || dst >= static_cast<int>(prev.size())) return r;
    if (prev[dst] == -1 && src != dst) return r;   // no path

    r.found = true;
    r.cost  = cost;

    for (int cur = dst; cur != -1; cur = prev[cur])
        r.path.push_back(cur);

    std::reverse(r.path.begin(), r.path.end());
    return r;
}

// ─────────────────────────────────────────────────────────────────────────────
// Dijkstra — guaranteed optimal for non-negative weights
// O((V + E) log V) with a binary min-heap
// ─────────────────────────────────────────────────────────────────────────────

inline PathResult dijkstra(const Graph& g, int src, int dst) {
    const int    n   = g.numNodes();
    const double INF = std::numeric_limits<double>::infinity();

    std::vector<double> dist(n, INF);
    std::vector<int>    prev(n, -1);

    // min-heap: (tentative distance, node id)
    using P = std::pair<double, int>;
    std::priority_queue<P, std::vector<P>, std::greater<P>> pq;

    dist[src] = 0.0;
    pq.push({0.0, src});

    int explored = 0;

    while (!pq.empty()) {
        auto [d, u] = pq.top(); pq.pop();

        // Lazy deletion: skip if we've already settled u with a shorter dist
        if (d > dist[u]) continue;

        ++explored;
        if (u == dst) break;   // early exit once destination is settled

        for (const Edge& e : g.neighbors(u)) {
            double nd = d + e.weight;
            if (nd < dist[e.to]) {   // relaxation
                dist[e.to] = nd;
                prev[e.to] = u;
                pq.push({nd, e.to});
            }
        }
    }

    return reconstruct(prev, src, dst, dist[dst], explored);
}

// ─────────────────────────────────────────────────────────────────────────────
// A* — same optimal path as Dijkstra, but explores fewer nodes by using
// the haversine distance to the goal as a heuristic.
// f(n) = g(n) + h(n)  where g = cost so far, h = haversine to dst
// ─────────────────────────────────────────────────────────────────────────────

inline PathResult astar(const Graph& g, int src, int dst) {
    const int    n   = g.numNodes();
    const double INF = std::numeric_limits<double>::infinity();

    std::vector<double> gScore(n, INF);
    std::vector<int>    prev(n, -1);
    std::vector<bool>   closed(n, false);

    using P = std::pair<double, int>;   // (f-score, node id)
    std::priority_queue<P, std::vector<P>, std::greater<P>> pq;

    gScore[src] = 0.0;
    pq.push({haversine(g.coord(src), g.coord(dst)), src});

    int explored = 0;

    while (!pq.empty()) {
        auto [f, u] = pq.top(); pq.pop();

        if (closed[u]) continue;
        closed[u] = true;
        ++explored;

        if (u == dst) break;

        for (const Edge& e : g.neighbors(u)) {
            if (closed[e.to]) continue;

            double tentative = gScore[u] + e.weight;
            if (tentative < gScore[e.to]) {
                gScore[e.to] = tentative;
                prev[e.to]   = u;
                double fscore = tentative + haversine(g.coord(e.to), g.coord(dst));
                pq.push({fscore, e.to});
            }
        }
    }

    return reconstruct(prev, src, dst, gScore[dst], explored);
}

// ─────────────────────────────────────────────────────────────────────────────
// Multi-stop (TSP) helpers
// ─────────────────────────────────────────────────────────────────────────────

inline double tourCost(const std::vector<int>& tour,
                       const std::vector<std::vector<double>>& D) {
    double total = 0.0;
    for (size_t i = 0; i + 1 < tour.size(); ++i)
        total += D[tour[i]][tour[i + 1]];
    return total;
}

// Nearest-neighbour heuristic: greedy initial tour starting from stop 0
inline std::vector<int> nearestNeighbour(const std::vector<std::vector<double>>& D) {
    const int k = static_cast<int>(D.size());
    std::vector<bool> visited(k, false);
    std::vector<int>  tour;
    tour.reserve(k + 1);

    int cur = 0;
    visited[cur] = true;
    tour.push_back(cur);

    for (int step = 1; step < k; ++step) {
        double best     = std::numeric_limits<double>::infinity();
        int    bestNext = -1;
        for (int j = 0; j < k; ++j) {
            if (!visited[j] && D[cur][j] < best) {
                best     = D[cur][j];
                bestNext = j;
            }
        }
        visited[bestNext] = true;
        tour.push_back(bestNext);
        cur = bestNext;
    }

    tour.push_back(0);   // return to depot
    return tour;
}

// 2-opt local search: un-cross the route until no improvement is found
inline void twoOpt(std::vector<int>& tour,
                   const std::vector<std::vector<double>>& D) {
    const int n = static_cast<int>(tour.size());
    bool improved = true;

    while (improved) {
        improved = false;
        for (int i = 1; i < n - 2; ++i) {
            for (int j = i + 1; j < n - 1; ++j) {
                // Current segment cost: i-1→i and j→j+1
                double before = D[tour[i - 1]][tour[i]] + D[tour[j]][tour[j + 1]];
                // After reversing i..j: i-1→j and i→j+1
                double after  = D[tour[i - 1]][tour[j]] + D[tour[i]][tour[j + 1]];

                if (after < before - 1e-9) {
                    std::reverse(tour.begin() + i, tour.begin() + j + 1);
                    improved = true;
                }
            }
        }
    }
}

// Full multi-stop solver: stops[0] is the depot; returns tour order + total cost
struct MultiStopResult {
    std::vector<int> stopOrder;   // indices into 'stops' vector
    double           totalCost;
};

inline MultiStopResult solveMultiStop(const Graph& g,
                                      const std::vector<int>& stops) {
    const int k = static_cast<int>(stops.size());
    if (k < 2) throw std::invalid_argument("Need at least 2 stops");

    // Build pairwise distance matrix using Dijkstra between every pair of stops
    std::vector<std::vector<double>> D(k, std::vector<double>(k, 0.0));
    for (int i = 0; i < k; ++i)
        for (int j = 0; j < k; ++j)
            if (i != j)
                D[i][j] = dijkstra(g, stops[i], stops[j]).cost;

    std::vector<int> tour = nearestNeighbour(D);
    twoOpt(tour, D);

    return {tour, tourCost(tour, D)};
}
