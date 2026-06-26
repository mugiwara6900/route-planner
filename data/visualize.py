"""
Visualise a computed route on an interactive Folium map.

Usage (after running the router and noting the path node IDs):
    python data/visualize.py <node_id1> <node_id2> ... <node_idN>

Example:
    python data/visualize.py 0 45 312 800 1200

Output: route_map.html  (open in any browser)

Requires: pip install folium
"""

import sys
import csv
import os

try:
    import folium
except ImportError:
    sys.exit("folium not installed.  Run: pip install folium")

DIR = os.path.dirname(__file__)
NODES_CSV = os.path.join(DIR, "nodes.csv")

def load_coords(nodes_csv):
    coords = {}
    with open(nodes_csv) as f:
        reader = csv.DictReader(f)
        for row in reader:
            coords[int(row["id"])] = (float(row["lat"]), float(row["lon"]))
    return coords


def main():
    if len(sys.argv) < 3:
        sys.exit("Usage: python data/visualize.py <node_id> <node_id> ...")

    path = [int(x) for x in sys.argv[1:]]
    coords = load_coords(NODES_CSV)

    missing = [n for n in path if n not in coords]
    if missing:
        sys.exit(f"Node IDs not found in nodes.csv: {missing}")

    route_latlon = [coords[n] for n in path]
    center       = route_latlon[len(route_latlon) // 2]

    m = folium.Map(location=center, zoom_start=14, tiles="OpenStreetMap")

    # Draw route polyline
    folium.PolyLine(route_latlon, color="royalblue", weight=4,
                    opacity=0.85, tooltip="Route").add_to(m)

    # Start / end markers
    folium.Marker(route_latlon[0],
                  popup=f"Start (node {path[0]})",
                  icon=folium.Icon(color="green", icon="play")).add_to(m)
    folium.Marker(route_latlon[-1],
                  popup=f"End (node {path[-1]})",
                  icon=folium.Icon(color="red", icon="flag")).add_to(m)

    out = "route_map.html"
    m.save(out)
    print(f"Map saved to {out} — open it in your browser.")


if __name__ == "__main__":
    main()
