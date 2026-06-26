#include "graph.hpp"
#include "algorithms.hpp"
#include <iostream>
#include <iomanip>
#include <chrono>
#include <string>
#include <vector>
#include <sstream>

static void printBanner() {
    std::cout << "\n"
              << "╔══════════════════════════════════════╗\n"
              << "║     Logistics Route Planner v1.0     ║\n"
              << "╚══════════════════════════════════════╝\n\n";
}

static void printResult(const std::string& label, const PathResult& r, double ms) {
    std::cout << "  [" << label << "]\n"
              << "    distance      : " << std::fixed << std::setprecision(1)
              << r.cost << " m  (" << r.cost / 1000.0 << " km)\n"
              << "    nodes explored: " << r.nodesExplored << "\n"
              << "    time          : " << ms << " ms\n"
              << "    path hops     : " << r.path.size() << "\n";
}

// ─── Point-to-point mode ───────────────────────────────────────────────────

static void runPointToPoint(const Graph& g) {
    int src, dst;
    std::cout << "Source node id      : "; std::cin >> src;
    std::cout << "Destination node id : "; std::cin >> dst;

    if (src < 0 || src >= g.numNodes() || dst < 0 || dst >= g.numNodes()) {
        std::cerr << "Node id out of range (0 – " << g.numNodes() - 1 << ")\n";
        return;
    }

    using Clock = std::chrono::high_resolution_clock;

    auto t0 = Clock::now();
    PathResult dj = dijkstra(g, src, dst);
    auto t1 = Clock::now();
    PathResult as = astar(g, src, dst);
    auto t2 = Clock::now();

    double djMs = std::chrono::duration<double, std::milli>(t1 - t0).count();
    double asMs = std::chrono::duration<double, std::milli>(t2 - t1).count();

    std::cout << "\n";
    if (!dj.found) {
        std::cout << "  No path exists between " << src << " and " << dst << "\n";
        return;
    }

    printResult("Dijkstra", dj, djMs);
    std::cout << "\n";
    printResult("A*      ", as, asMs);

    // Savings summary
    double pct = 100.0 * (1.0 - static_cast<double>(as.nodesExplored)
                                / static_cast<double>(dj.nodesExplored));
    std::cout << "\n  A* explored " << std::fixed << std::setprecision(1)
              << pct << "% fewer nodes than Dijkstra\n";

    // Both algorithms must produce the same cost (sanity check)
    if (std::abs(dj.cost - as.cost) > 1.0) {
        std::cout << "  WARNING: costs differ — check heuristic admissibility\n";
    }

    // Print path node IDs so the user can pipe them into visualize.py
    std::cout << "\n  Path node IDs (for visualize.py):\n  ";
    for (int nid : dj.path) std::cout << nid << " ";
    std::cout << "\n\n  Run: python data/visualize.py";
    for (int nid : dj.path) std::cout << " " << nid;
    std::cout << "\n";
}

// ─── Multi-stop mode ───────────────────────────────────────────────────────

static void runMultiStop(const Graph& g) {
    std::cout << "Enter stop node ids separated by spaces (first = depot), "
              << "then press Enter:\n> ";
    std::cin.ignore();
    std::string line;
    std::getline(std::cin, line);

    std::vector<int> stops;
    std::istringstream ss(line);
    int id;
    while (ss >> id) {
        if (id < 0 || id >= g.numNodes()) {
            std::cerr << "Node " << id << " out of range — skipping\n";
            continue;
        }
        stops.push_back(id);
    }

    if (stops.size() < 2) {
        std::cerr << "Need at least 2 valid stop ids\n";
        return;
    }

    std::cout << "\nComputing " << stops.size() << "-stop tour "
              << "(building " << stops.size() * stops.size() << " pairwise paths)…\n";

    using Clock = std::chrono::high_resolution_clock;
    auto t0 = Clock::now();
    MultiStopResult result = solveMultiStop(g, stops);
    auto t1 = Clock::now();

    double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

    std::cout << "\n  Tour order (stop indices): ";
    for (int idx : result.stopOrder) std::cout << idx << " ";

    std::cout << "\n  Tour order (node ids)    : ";
    for (int idx : result.stopOrder) std::cout << stops[idx] << " ";

    std::cout << "\n  Total route distance     : "
              << std::fixed << std::setprecision(1)
              << result.totalCost << " m  (" << result.totalCost / 1000.0 << " km)\n"
              << "  Compute time             : " << ms << " ms\n";
}

// ─── Benchmark mode ────────────────────────────────────────────────────────

static void runBenchmark(const Graph& g) {
    int reps;
    std::cout << "How many random source-destination pairs to benchmark? ";
    std::cin >> reps;

    std::srand(42);
    double totalDjMs = 0, totalAsMs = 0;
    long long totalDjExp = 0, totalAsExp = 0;
    int n = g.numNodes();

    using Clock = std::chrono::high_resolution_clock;

    for (int i = 0; i < reps; ++i) {
        int src = std::rand() % n;
        int dst = std::rand() % n;

        auto t0 = Clock::now();
        PathResult dj = dijkstra(g, src, dst);
        auto t1 = Clock::now();
        PathResult as = astar(g, src, dst);
        auto t2 = Clock::now();

        if (!dj.found) continue;
        totalDjMs  += std::chrono::duration<double, std::milli>(t1 - t0).count();
        totalAsMs  += std::chrono::duration<double, std::milli>(t2 - t1).count();
        totalDjExp += dj.nodesExplored;
        totalAsExp += as.nodesExplored;
    }

    std::cout << "\n  Averaged over " << reps << " queries:\n"
              << "  ┌──────────────────┬────────────┬──────────────┐\n"
              << "  │ Algorithm        │ Time (ms)  │ Nodes expl.  │\n"
              << "  ├──────────────────┼────────────┼──────────────┤\n"
              << "  │ Dijkstra         │ " << std::setw(10) << std::fixed
              << std::setprecision(3) << totalDjMs  / reps
              << " │ " << std::setw(12) << totalDjExp / reps << " │\n"
              << "  │ A*               │ " << std::setw(10)
              << totalAsMs / reps
              << " │ " << std::setw(12) << totalAsExp / reps << " │\n"
              << "  └──────────────────┴────────────┴──────────────┘\n"
              << "  A* speedup: "
              << std::setprecision(1) << (double)totalDjExp / (double)totalAsExp
              << "x fewer nodes explored\n";
}

// ─── Entry point ──────────────────────────────────────────────────────────

int main(int argc, char* argv[]) {
    // Default CSV paths; can override via argv
    std::string nodesFile = "data/nodes.csv";
    std::string edgesFile = "data/edges.csv";
    if (argc == 3) { nodesFile = argv[1]; edgesFile = argv[2]; }

    try {
        printBanner();
        std::cout << "Loading graph from CSVs…\n";
        Graph g = loadGraph(nodesFile, edgesFile);
        std::cout << "  nodes : " << g.numNodes() << "\n\n";

        std::cout << "Mode:\n"
                  << "  1  Point-to-point (Dijkstra vs A*)\n"
                  << "  2  Multi-stop delivery tour\n"
                  << "  3  Benchmark (random pairs)\n"
                  << "Choice: ";
        int mode;
        std::cin >> mode;
        std::cout << "\n";

        if      (mode == 1) runPointToPoint(g);
        else if (mode == 2) runMultiStop(g);
        else if (mode == 3) runBenchmark(g);
        else    std::cerr << "Unknown mode\n";

    } catch (const std::exception& e) {
        std::cerr << "Fatal: " << e.what() << "\n";
        return 1;
    }

    std::cout << "\n";
    return 0;
}
