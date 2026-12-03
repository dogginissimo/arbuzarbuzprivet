import random
import time

import matplotlib.pyplot as plt
import osmnx as ox

from algs import (dijkstra, double_dijkstra, astar, double_astar, greedy,
                  reverse_path, h)

CACHE_FILE = "tashkent_drive.graphml"
SEED = None           # None: новая случайная пара при каждом запуске; число: фиксированная пара
MIN_KM = 8.0          # минимальное расстояние между стартом и целью по прямой
OUT_FILE = "all_algorithms.png"


def build_graph():
    G = ox.load_graphml(CACHE_FILE)
    G = ox.truncate.largest_component(G, strongly=True)

    coords = {}
    for node, data in G.nodes(data=True):
        coords[node] = (data["y"], data["x"])

    adj = {node: {} for node in G.nodes()}
    for u, v, data in G.edges(data=True):
        w = data["length"]
        if v not in adj[u] or w < adj[u][v]:
            adj[u][v] = w
    for node in adj:
        adj[node] = list(adj[node].items())
    return G, adj, coords


def pick_pair(coords, seed, min_km):
    rng = random.Random(seed)
    nodes = list(coords)
    while True:
        a, b = rng.choice(nodes), rng.choice(nodes)
        if h(coords[a], coords[b]) >= min_km * 1000:
            return a, b


def draw(ax, G, coords, path, start, goal, title, optimal=None):
    ox.plot_graph(G, ax=ax, node_size=0, edge_color="#c8c8c8", edge_linewidth=0.3,
                  bgcolor="white", show=False, close=False)
    if optimal is not None and optimal != path:
        ox_xs = [coords[n][1] for n in optimal]
        ox_ys = [coords[n][0] for n in optimal]
        ax.plot(ox_xs, ox_ys, color="#333333", linewidth=1.2, linestyle="--",
                zorder=3, label="оптимальный")
    xs = [coords[n][1] for n in path]
    ys = [coords[n][0] for n in path]
    ax.plot(xs, ys, color="red", linewidth=2.5, zorder=4)
    ax.scatter([coords[start][1]], [coords[start][0]], c="green", s=90, zorder=5, label="старт")
    ax.scatter([coords[goal][1]], [coords[goal][0]], c="blue", s=90, zorder=5, label="цель")
    ax.legend(loc="lower right")
    ax.set_title(title, fontsize=13)


def draw_table(ax, rows):
    ax.axis("off")
    table = ax.table(
        cellText=rows,
        colLabels=["Алгоритм", "Длина, км", "Растяжение", "Время, с"],
        loc="center",
        cellLoc="center",
        colWidths=[0.40, 0.20, 0.22, 0.18],
    )
    table.auto_set_font_size(False)
    table.set_fontsize(13)
    table.scale(1, 2.4)
    ax.set_title("Сводка", fontsize=13)


def main():
    G, adj, coords = build_graph()
    radj = reverse_path(adj)
    seed = SEED if SEED is not None else random.randrange(10**6)
    print("seed:", seed, "(впиши его в SEED, чтобы повторить эту пару)")
    start, goal = pick_pair(coords, seed, MIN_KM)
    print("старт:", start, "цель:", goal,
          "по прямой: %.1f км" % (h(coords[start], coords[goal]) / 1000))

    algos = [
        ("Dijkstra", lambda: dijkstra(adj, start, goal)),
        ("Двусторонний Dijkstra", lambda: double_dijkstra(adj, radj, start, goal)),
        ("A*", lambda: astar(adj, coords, start, goal)),
        ("Двусторонний A*", lambda: double_astar(adj, coords, radj, start, goal)),
        ("Greedy", lambda: greedy(adj, coords, start, goal)),
    ]

    results = []
    for name, run in algos:
        t = time.perf_counter()
        path, length = run()
        elapsed = time.perf_counter() - t
        results.append((name, path, length, elapsed))
        print("%-22s %.1f м, %d узлов в пути, %.2f с" % (name, length, len(path), elapsed))

    optimal_path, optimal_len = results[0][1], results[0][2]
    for name, path, length, _ in results[:4]:
        if abs(length - optimal_len) > 1e-6:
            print("ВНИМАНИЕ: %s дал другую длину, чем Dijkstra" % name)

    fig, axes = plt.subplots(2, 3, figsize=(21, 14))
    flat = axes.flatten()
    table_rows = []
    for ax, (name, path, length, elapsed) in zip(flat, results):
        stretch = length / optimal_len
        title = "%s\n%.2f км, %.2f с" % (name, length / 1000, elapsed)
        if stretch > 1 + 1e-9:
            title += ", +%.0f%% к оптимальному" % ((stretch - 1) * 100)
        draw(ax, G, coords, path, start, goal, title,
             optimal=optimal_path if name == "Greedy" else None)
        table_rows.append([name, "%.2f" % (length / 1000), "%.3f" % stretch, "%.2f" % elapsed])
    draw_table(flat[5], table_rows)

    fig.tight_layout()
    fig.savefig(OUT_FILE, dpi=110)
    print("сохранено:", OUT_FILE)
    plt.show()


if __name__ == "__main__":
    main()
