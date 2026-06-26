#pragma once
#include <vector>
#include <string>
#include <fstream>
#include <sstream>
#include <stdexcept>

struct Edge {
    int    to;
    double weight;   // metres
};

struct NodeCoord {
    double lat;
    double lon;
};

class Graph {
public:
    void addNode(double lat, double lon) {
        coords.push_back({lat, lon});
        adj.emplace_back();   // empty neighbour list for this node
    }

    // Directed edge u -> v
    void addEdge(int u, int v, double w) {
        adj[u].push_back({v, w});
    }

    int numNodes() const { return static_cast<int>(adj.size()); }

    const std::vector<Edge>& neighbors(int u) const { return adj[u]; }

    const NodeCoord& coord(int u) const { return coords[u]; }

private:
    std::vector<std::vector<Edge>> adj;   // adjacency list
    std::vector<NodeCoord>         coords;
};

// Load graph from the two CSVs produced by data/prep_graph.py
inline Graph loadGraph(const std::string& nodesFile,
                       const std::string& edgesFile) {
    Graph g;
    std::string line;

    // --- nodes.csv: id, lat, lon ---
    std::ifstream nf(nodesFile);
    if (!nf) throw std::runtime_error("Cannot open " + nodesFile);

    std::getline(nf, line); // skip header

    // IDs are 0..N-1 but we read them explicitly to be safe
    std::vector<NodeCoord> tmp;
    while (std::getline(nf, line)) {
        if (line.empty()) continue;
        std::stringstream ss(line);
        std::string sid, slat, slon;
        std::getline(ss, sid,  ',');
        std::getline(ss, slat, ',');
        std::getline(ss, slon, ',');

        int id = std::stoi(sid);
        if (static_cast<int>(tmp.size()) <= id)
            tmp.resize(id + 1, {0.0, 0.0});
        tmp[id] = {std::stod(slat), std::stod(slon)};
    }

    for (auto& c : tmp) g.addNode(c.lat, c.lon);

    // --- edges.csv: u, v, length ---
    std::ifstream ef(edgesFile);
    if (!ef) throw std::runtime_error("Cannot open " + edgesFile);

    std::getline(ef, line); // skip header

    while (std::getline(ef, line)) {
        if (line.empty()) continue;
        std::stringstream ss(line);
        std::string su, sv, sw;
        std::getline(ss, su, ',');
        std::getline(ss, sv, ',');
        std::getline(ss, sw, ',');

        int    u = std::stoi(su);
        int    v = std::stoi(sv);
        double w = std::stod(sw);

        if (u < g.numNodes() && v < g.numNodes() && w >= 0.0)
            g.addEdge(u, v, w);
    }

    return g;
}
