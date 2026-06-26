#include "../src/graph.hpp"
#include "../src/algorithms.hpp"
#include <cassert>
#include <iostream>
#include <cmath>

// Helper: print pass/fail with a label
static void check(const char* label, bool cond) {
    std::cout << (cond ? "  PASS" : "  FAIL") << "  " << label << "\n";
    assert(cond);
}

// ──────────────────────────────────────────────────────────────────────────
// Test graph (hand-verified):
//
//   0 --1--> 1 --1--> 2 --1--> 3
//   └────5────────────────────►┘
//
// Shortest 0→3 is 0→1→2→3 = 3.0
// Direct  0→3 edge = 5.0 (longer, should not be chosen)
// ──────────────────────────────────────────────────────────────────────────

static Graph buildTestGraph() {
    Graph g;
    // Zero coordinates so haversine = 0 (admissible); this keeps
    // correctness tests clean without tying edge weights to real distances.
    g.addNode(0.0, 0.0);   // 0
    g.addNode(0.0, 0.0);   // 1
    g.addNode(0.0, 0.0);   // 2
    g.addNode(0.0, 0.0);   // 3
    g.addNode(0.0, 0.0);   // 4  isolated (for no-path test)

    g.addEdge(0, 1, 1.0);
    g.addEdge(1, 2, 1.0);
    g.addEdge(2, 3, 1.0);
    g.addEdge(0, 3, 5.0);   // longer direct edge
    return g;
}

int main() {
    std::cout << "\n=== Route Planner Unit Tests ===\n\n";

    Graph g = buildTestGraph();

    // ── Dijkstra tests ────────────────────────────────────────────────────

    {
        PathResult r = dijkstra(g, 0, 3);
        check("Dijkstra: path found",        r.found);
        check("Dijkstra: optimal cost = 3",  std::abs(r.cost - 3.0) < 1e-9);
        check("Dijkstra: path = 0,1,2,3",
              r.path.size() == 4 &&
              r.path[0] == 0 && r.path[1] == 1 &&
              r.path[2] == 2 && r.path[3] == 3);
    }

    {
        // Direct edge
        PathResult r = dijkstra(g, 0, 1);
        check("Dijkstra: direct edge cost = 1", r.found && std::abs(r.cost - 1.0) < 1e-9);
    }

    {
        // Source == destination
        PathResult r = dijkstra(g, 2, 2);
        check("Dijkstra: src==dst cost = 0",
              r.found && std::abs(r.cost - 0.0) < 1e-9);
    }

    {
        // No path (node 4 has no incoming edges from 0..3)
        PathResult r = dijkstra(g, 0, 4);
        check("Dijkstra: no path returns !found", !r.found);
    }

    // ── A* tests ──────────────────────────────────────────────────────────

    {
        PathResult r = astar(g, 0, 3);
        check("A*: path found",        r.found);
        check("A*: optimal cost = 3",  std::abs(r.cost - 3.0) < 1e-9);
    }

    {
        // Both algorithms must agree on cost
        PathResult dj = dijkstra(g, 0, 3);
        PathResult as = astar(g, 0, 3);
        check("Dijkstra == A* cost",   std::abs(dj.cost - as.cost) < 1e-9);
    }

    {
        PathResult r = astar(g, 2, 2);
        check("A*: src==dst cost = 0", r.found && std::abs(r.cost - 0.0) < 1e-9);
    }

    {
        PathResult r = astar(g, 0, 4);
        check("A*: no path returns !found", !r.found);
    }

    // A* must explore <= nodes Dijkstra explored (heuristic only helps)
    {
        PathResult dj = dijkstra(g, 0, 3);
        PathResult as = astar(g, 0, 3);
        check("A* explores <= nodes vs Dijkstra",
              as.nodesExplored <= dj.nodesExplored);
    }

    // ── Multi-stop tests ──────────────────────────────────────────────────

    {
        // Tour: depot=0, stops={0,1,2,3}, must return to depot
        std::vector<int> stops = {0, 1, 2, 3};
        MultiStopResult ms = solveMultiStop(g, stops);
        check("Multi-stop: tour starts and ends at depot",
              ms.stopOrder.front() == 0 && ms.stopOrder.back() == 0);
        check("Multi-stop: visits all stops",
              ms.stopOrder.size() == stops.size() + 1);
        check("Multi-stop: positive total cost", ms.totalCost > 0.0);
    }

    std::cout << "\nAll tests passed.\n\n";
    return 0;
}
