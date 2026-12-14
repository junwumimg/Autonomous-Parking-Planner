"""Reproducible synthetic district. Routing uses only directed road edges."""
import csv
from math import dist, sin


import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection, PolyCollection
import numpy as np

from .routing import astar

W, H = 45, 31
START, GOAL = (3, 8), (41, 20)


def xy(node):
    x, y = node
    return np.array([.15*x+.25*sin(y/5)+.045*sin(x*.8+y*.4),
                     .14*y+.17*sin(x/6)+.032*sin(y*.9-x*.3)])


def network(closed=False):
    rng = np.random.default_rng(510)
    graph = {(x, y): {} for x in range(W) for y in range(H)}
    for u in graph:
        x, y = u
        for v in ((x+1, y), (x, y+1)):
            if v not in graph:
                continue
            horizontal = v[0] != x
            bridge = horizontal and x == 22
            if bridge and y not in (5, 15, 25):
                continue
            arterial = y in (5, 15, 25) if horizontal else x in (4, 13, 32, 40)
            if not arterial and rng.random() < .23:
                continue
            speed = 60 if arterial else int(rng.choice([15, 20, 25, 30]))
            if horizontal and y == 15:
                speed = 18
            direction = 0 if arterial else int(rng.choice([-1, 0, 1], p=[.18, .64, .18]))
            if closed and bridge and y == 5:
                continue
            edge = dist(xy(u), xy(v)), speed
            if direction >= 0:
                graph[u][v] = edge
            if direction <= 0:
                graph[v][u] = edge
    return graph


def search(graph, objective, informed):
    def edges(u):
        for v, (length, speed) in graph[u].items():
            yield v, length if objective == "distance" else length/speed
    coords = {p: xy(p) for p in graph}
    def estimate(u):
        return dist(coords[u], coords[GOAL])/(60 if objective == "time" else 1) if informed else 0
    return astar(START, GOAL, edges, estimate)


def blocks():
    rng = np.random.default_rng(845)
    buildings, parks, river = [], [], []
    for x in range(W-1):
        for y in range(H-1):
            a, b, c, d = [xy(p) for p in ((x, y), (x+1, y), (x+1, y+1), (x, y+1))]
            if x == 22:
                river.append([a, b, c, d])
                continue
            if rng.random() < .06:
                parks.append([a, b, c, d])
                continue
            def pt(i, j):
                return (1-j)*((1-i)*a+i*b)+j*((1-i)*d+i*c)
            for i in (.1, .55):
                for j in (.1, .55):
                    w, h = rng.uniform(.2, .36, 2)
                    buildings.append([pt(i, j), pt(i+w, j), pt(i+w, j+h), pt(i, j+h)])
    return buildings, parks, river


def main():
    fig, ax = plt.subplots(figsize=(13, 8.7), layout="constrained")
    ax.set_facecolor("#f5f3eb")
    buildings, parks, river = blocks()
    for polygons, color in [(buildings, "#dce0e4"), (parks, "#c1e1be"), (river, "#8dc8ef")]:
        ax.add_collection(PolyCollection(polygons, facecolors=color, edgecolors="none"))
    base = network()
    print(len(base), sum(map(len, base.values())), len(buildings))
    for major in (False, True):
        lines = [(xy(u), xy(v)) for u in base for v, (_, s) in base[u].items() if (s == 60) == major]
        ax.add_collection(LineCollection(lines, colors="#e3b767" if major else "#b2bdc7",
                                         linewidths=2 if major else .65))
    rows = []
    for mode, closed, title, color, style in [
            ("distance", False, "Shortest", "#3946ae", "-"),
            ("time", False, "Fastest", "#007d61", "-"),
            ("time", True, "South bridge closed", "#c34a20", "--")]:
        graph = network(closed)
        for informed in (False, True):
            path, cost, expanded = search(graph, mode, informed)
            if not path:
                raise ValueError("no route")
            if informed and abs(cost-reference) > 1e-9:
                raise ValueError("cost mismatch")
            reference = cost
            edges = [graph[u][v] for u, v in zip(path, path[1:])]
            length, mins = sum(d for d, _ in edges), sum(60*d/v for d, v in edges)
            rows.append([title, "A*" if informed else "Dijkstra", length, mins, expanded, path])
            print(rows[-1][:-1])
        ax.plot(*zip(*map(xy, path)), lw=3.2, color=color, ls=style,
                label=f"{title}   {length:.2f} km / {mins:.1f} min")
    for p, name in [(START, "START"), (GOAL, "GOAL")]:
        ax.scatter(*xy(p), s=140, color="#132845", edgecolors="white", zorder=5)
        ax.annotate(name, xy(p), xytext=(0, 13), textcoords="offset points",
                    weight="bold", ha="center", bbox=dict(fc="white", ec="none", pad=2))
    ax.set_aspect("equal")
    ax.autoscale()
    ax.margins(.015)
    ax.axis("off")
    ax.set_title("Cross-river routing   /   Synthetic district", loc="left", fontsize=17, weight="bold")
    ax.legend(loc="upper center", bbox_to_anchor=(.5, -.01), ncol=3, frameon=False)
    fig.savefig("results/district.png", dpi=165)
    with open("results/district.csv", "w", encoding="utf8", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["scenario", "algorithm", "km", "minutes", "expanded", "nodes"])
        w.writerows(rows)


if __name__ == "__main__":
    main()
