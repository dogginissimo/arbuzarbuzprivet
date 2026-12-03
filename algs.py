from math import radians, sin, cos, asin, sqrt

##############################################################
LAT = 111320.0
LON = 83700.0
def h(a,b):
    dy=(a[0]-b[0])*LAT
    dx=(a[1]-b[1])*LON
    return sqrt(dy*dy+dx*dx)

def restore_path(prev, start, goal):
    path = [goal]
    while path[-1] != start: #когда последний узел это start, то заканчиваем(достроили путь)
        path.append(prev[path[-1]])
    path.reverse()
    return path

def dijkstra(adj, start, goal):
    weight={start: 0.0}
    done=set()
    prev = {}
    while True:
        now_uzel = [n for n in weight if n not in done]
        if not now_uzel:
            break
        u = min(now_uzel, key=lambda n: weight[n])
        d = weight[u]
        done.add(u)
        if u == goal: #по-любому будет кратчайшим
            return restore_path(prev, start, goal), d
        for v, w in adj[u]: #достаём соседей
            newd = d + w
            if v not in weight or newd<weight[v]:
                weight[v]=newd
                prev[v]=u
    return None, float("inf")
#######################################################################

def reverse_path(adj): #откуда можно прийти в узел, для двойных
    radj = {u: [] for u in adj}
    for u in adj:
        for v, w in adj[u]:
            radj[v].append((u,w))
    return radj

def double_dijkstra(adj, radj, start, goal):
    weight_a={start:0.0}
    weight_b={goal:0.0}
    done_a=set()
    done_b=set()
    prev_a={}
    prev_b={}
    best = float("inf") #кратчайший путь через точку встречи
    meet = None #точка встречи (узел)
    if (start == goal):
        return [start], 0.0
    while True:
        cand_a = [n for n in weight_a if n not in done_a]
        cand_b = [n for n in weight_b if n not in done_b]
        if not cand_a or not cand_b:
            break
        min_a = min(weight_a[n] for n in cand_a)
        min_b = min(weight_b[n] for n in cand_b)
        if min_a+min_b >= best: #допустим, самый дешёвый путь у прямой и обратной
            break               #сторон стоит больше и так самого оптимального,
                                #тогда даже логически видно, что короче пути не найдётся из новых
        if min_a<=min_b:#кто первый
            u = min(cand_a, key=lambda n: weight_a[n])
            d = weight_a[u]
            done_a.add(u)
            for v, w in adj[u]:
                newd = d + w
                if v not in weight_a or newd<weight_a[v]:
                    weight_a[v]=newd
                    prev_a[v]=u
                if v in weight_b:
                    total = weight_a[v]+weight_b[v]
                    if total<best:
                        best = total
                        meet = v
        else:
            u = min(cand_b, key=lambda n: weight_b[n])
            d = weight_b[u]
            done_b.add(u)
            for v, w in radj[u]:
                newd = d + w
                if v not in weight_b or newd<weight_b[v]:
                    weight_b[v]=newd
                    prev_b[v]=u
                if v in weight_a:
                    total = weight_a[v]+weight_b[v]
                    if total<best:
                        best = total
                        meet=v
    if meet is None:
        return None, float("inf")
    left = restore_path(prev_a, start, meet) #от начала до встречи
    right = []
    node = meet
    while node != goal:
        node = prev_b[node] #у нас список же был radj, т.е реверснутый, поэтому он будет так строиться
        right.append(node)
    return left + right, best

def astar(adj,coords, start, goal):
    weight = {start: 0.0}
    done = set()
    prev = {}
    f={start: h(coords[start], coords[goal])}
    while True:
        now_uzel = [n for n in weight if n not in done]
        if not now_uzel:
            break
        u = min(now_uzel, key=lambda n: f[n])#берём минимум по весу+дист
        d = weight[u]
        done.add(u)
        if u == goal:  # по-любому будет кратчайшим
            return restore_path(prev, start, goal), d
        for v, w in adj[u]:  # достаём соседей
            newd = d + w
            if v not in weight or newd < weight[v]:
                weight[v] = newd
                prev[v] = u
                f[v]=newd+h(coords[v], coords[goal]) #считаем дистанцию от точки до цели
    return None, float("inf")

def double_astar(adj, coords, radj, start, goal):
    weight_a = {start: 0.0}
    weight_b = {goal:0.0}
    f_a={start: h(coords[start], coords[goal])}
    f_b={goal:h(coords[goal], coords[start])}
    done_a = set()
    done_b = set()
    prev_a={}
    prev_b={}
    best=float("inf")
    meet = None
    if(start == goal):
        return [start], 0.0
    while True:
        cand_a = [n for n in weight_a if n not in done_a]
        cand_b = [n for n in weight_b if n not in done_b]
        if not cand_a or not cand_b:
            break
        min_a = min(f_a[n] for n in cand_a)
        min_b = min(f_b[n] for n in cand_b)
        if max(min_a, min_b)>=best:
            break
        if min_a<=min_b:
            u=min(cand_a, key=lambda n: f_a[n])
            d=weight_a[u]
            done_a.add(u)
            for v, w in adj[u]:
                newd = d + w
                if v not in weight_a or newd<weight_a[v]:
                    weight_a[v]=newd
                    f_a[v]=newd+h(coords[v], coords[goal])
                    prev_a[v]=u
                if v in weight_b:
                    total=weight_a[v]+weight_b[v]
                    if total<best:
                        best=total
                        meet=v
        else:
            u=min(cand_b, key=lambda n: f_b[n])
            d=weight_b[u]
            done_b.add(u)
            for v, w in radj[u]:
                newd = d + w
                if v not in weight_b or newd<weight_b[v]:
                    weight_b[v]=newd
                    f_b[v]=newd+h(coords[v], coords[start])
                    prev_b[v]=u
                if v in weight_a:
                    total=weight_a[v]+weight_b[v]
                    if total<best:
                        best=total
                        meet=v
    if meet is None:
        return None, float("inf")
    left = restore_path(prev_a, start, meet)
    right = []
    node = meet
    while node != goal:
        node = prev_b[node]
        right.append(node)
    return left + right, best

def greedy(adj, coords, start, goal):
    g={start: 0.0}
    prev={}
    done=set()
    open=[start]

    while open:
        u=min(open, key=lambda n: h(coords[n], coords[goal]))
        open.remove(u) #аналогия weight, нам надо откуда-то брать узлы
        done.add(u)

        if u == goal:
            return restore_path(prev, start, goal), g[u]

        for v, w in adj[u]:
            if v in done:
                continue
            nd=g[u]+w
            if v not in g:
                g[v]=nd
                prev[v]=u
                open.append(v)
            elif nd<g[v]:
                g[v]=nd
                prev[v]=u
    return None, float("inf")