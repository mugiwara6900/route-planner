"""
Shows which node IDs correspond to interesting geographic locations,
so you can pick meaningful source/destination pairs for the router.

Usage:
    python data/explore_nodes.py
"""

import csv
import os

DIR       = os.path.dirname(__file__)
NODES_CSV = os.path.join(DIR, "nodes.csv")

def load():
    nodes = {}
    with open(NODES_CSV) as f:
        for row in csv.DictReader(f):
            nodes[int(row["id"])] = (float(row["lat"]), float(row["lon"]))
    return nodes

def main():
    nodes = load()
    ids   = list(nodes.keys())

    lats  = {i: nodes[i][0] for i in ids}
    lons  = {i: nodes[i][1] for i in ids}

    north = max(ids, key=lambda i: lats[i])
    south = min(ids, key=lambda i: lats[i])
    east  = max(ids, key=lambda i: lons[i])
    west  = min(ids, key=lambda i: lons[i])

    # Centroid
    avg_lat = sum(lats.values()) / len(lats)
    avg_lon = sum(lons.values()) / len(lons)
    center  = min(ids, key=lambda i: (lats[i]-avg_lat)**2 + (lons[i]-avg_lon)**2)

    print(f"\nGraph: {len(nodes)} nodes\n")
    print(f"{'Label':<20} {'Node ID':>8}   {'Lat':>10}  {'Lon':>10}")
    print("-" * 56)
    for label, nid in [("Northernmost", north), ("Southernmost", south),
                       ("Easternmost",  east),  ("Westernmost",  west),
                       ("Center",       center)]:
        lat, lon = nodes[nid]
        print(f"{label:<20} {nid:>8}   {lat:>10.5f}  {lon:>10.5f}")

    print()
    print("Suggested source/destination pairs for interesting routes:")
    print(f"  Long diagonal  : {north} → {south}")
    print(f"  East–West      : {west}  → {east}")
    print(f"  Center → North : {center} → {north}")
    print(f"  Center → South : {center} → {south}")
    print()
    print("Paste the node IDs directly into the router when prompted.")
    print(f"Copy the path IDs it prints, then run:")
    print(f"  python data/visualize.py <id1> <id2> ... <idN>")

if __name__ == "__main__":
    main()
