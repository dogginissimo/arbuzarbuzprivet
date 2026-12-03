import os
import osmnx as ox

CACHE_FILE = "tashkent_drive.graphml"

if os.path.exists(CACHE_FILE):
    print("гружу карту с диска")
    G = ox.load_graphml(CACHE_FILE)
else:
    print("качаю карту с инета")
    G=ox.graph_from_place("Tashkent, Uzbekistan", network_type='drive')
    ox.save_graphml(G,CACHE_FILE)
#по итогу если карта уже есть, то мы просто берём с диска,
#если нет, то грузим, причём только drive тайп, т.е пешеходных ш
#по типу шевченко не будет
print("чистим дороги неверного формата (условные островки)")
print("до:", G.number_of_nodes(), "узлов", G.number_of_edges(), "рёбер")
#за один проход с помощью выбора множеств получаем наибольший ЦЕЛЫЙ граф
G=ox.truncate.largest_component(G, strongly=True)
print("после:", G.number_of_nodes(), "узлов", G.number_of_edges(), "рёбер")

#координаты узла в формате (широта, долгота)
coords = {}
for node, data in G.nodes(data=True):
    coords[node]=(data["y"], data["x"]) #словарь айдишек узлов с их кордами

#список смежности (соседей) в формате [(сосед, длина), ...]
adj = {}
for node in G.nodes(): #сколько там узлов, столько и берём
    adj[node]={}

for u, v, data in G.edges(data=True): #откуда, куда и длина
    w=data["length"]
    if v not in adj[u] or w<adj[u][v]: #либо ребра ещё нет, либо новое короче
        adj[u][v]=w#конструкция формата словарь[ключ], где сам ключ даёт доступ
        #к другому словарю (соседям, точнее конкретному соседу)
        #оговорюсь, не совсем словарю, скорее длине

for node in adj:
    adj[node]=list(adj[node].items())
    #мы переводим в список ради того, чтобы потом тупо перебирать по соседям
    #по словарю неудобно, а список может просто перебирать элементы
    #которые являются соседями, и смотреть их длину,

print("\nузлов:", len(adj), "рёбер:", sum(len(n) for n in adj.values()))
#выше берёт списки соседей, а потом количество элементов там (соседей, т.е рёбер)
#рёбра вида A->B и B->A разные