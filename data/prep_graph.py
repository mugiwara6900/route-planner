"""
Run once to download a real road network from OpenStreetMap and save it as
two flat CSV files the C++ engine can read.

Usage:
    pip install osmnx
    python data/prep_graph.py

Output:
    data/nodes.csv   — id, lat, lon
    data/edges.csv   — u, v, length   (directed, metres)
"""

import os
import sys

try:
    import osmnx as ox
except ImportError:
    sys.exit("osmnx not installed. Run: pip install osmnx")

import csv

PLACE   = "Kharagpur, West Bengal, India"
# Fallback: if the place name fails, use a coordinate + radius (metres)
FALLBACK_POINT  = (22.3149, 87.3105)
FALLBACK_DIST   = 3000

OUT_DIR = os.path.dirname(__file__)
NODES_OUT = os.path.join(OUT_DIR, "nodes.csv")
EDGES_OUT = os.path.join(OUT_DIR, "edges.csv")


def download_graph():
    print(f"Downloading road network for: {PLACE}")
    try:
        G = ox.graph_from_place(PLACE, network_type="drive")
    except Exception as e:
        print(f"Place query failed ({e}). Trying coordinate fallback…")
        G = ox.graph_from_point(FALLBACK_POINT, dist=FALLBACK_DIST,
                                network_type="drive")
    return G


def write_csvs(G):
    # OSM node IDs are large integers; remap to 0..N-1 so C++ arrays are cheap
    id_map = {osmid: i for i, osmid in enumerate(G.nodes())}

    with open(NODES_OUT, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["id", "lat", "lon"])
        for osmid, data in G.nodes(data=True):
            w.writerow([id_map[osmid], data["y"], data["x"]])  # y=lat, x=lon

    with open(EDGES_OUT, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["u", "v", "length"])
        for u, v, data in G.edges(data=True):
            length = data.get("length", 0.0)
            w.writerow([id_map[u], id_map[v], float(length)])

    n_nodes = G.number_of_nodes()
    n_edges = G.number_of_edges()
    print(f"Wrote {NODES_OUT}  ({n_nodes} nodes)")
    print(f"Wrote {EDGES_OUT}  ({n_edges} edges)")
    print(f"\nSample node IDs to try: 0, 1, 100, 500, {n_nodes // 2}")
    return n_nodes, n_edges


if __name__ == "__main__":
    G = download_graph()
    write_csvs(G)
