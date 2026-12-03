import osmnx as ox
import matplotlib.pyplot as plt

CACHE_FILE = "tashkent_drive.graphml"

# граф до и после чистки
G_full = ox.load_graphml(CACHE_FILE)
G_clean = ox.truncate.largest_component(G_full, strongly=True)

# какие узлы выкинули: разность множеств ID
removed = set(G_full.nodes) - set(G_clean.nodes)
print("выкинуто узлов:", len(removed))

# ссылки на каждый выкинутый узел, чтобы открыть его на openstreetmap.org и сравнить
for n in removed:
    d = G_full.nodes[n]
    print(f"{n}: ({d['y']:.5f}, {d['x']:.5f})  https://www.openstreetmap.org/node/{n}")

# рисуем весь город серым
fig, ax = ox.plot_graph(
    G_full,
    node_size=0,
    edge_color="#999999",
    edge_linewidth=0.4,
    bgcolor="white",
    show=False,
    close=False,
)

# поверх красным крупно — выкинутые узлы (иначе на карте города их не видно)
xs = [G_full.nodes[n]["x"] for n in removed]
ys = [G_full.nodes[n]["y"] for n in removed]
ax.scatter(xs, ys, c="red", s=60, zorder=5, label=f"выкинуто ({len(removed)})")
ax.legend(loc="lower right")
ax.set_title(f"до: {G_full.number_of_nodes()} узлов, после: {G_clean.number_of_nodes()}")

plt.show()
