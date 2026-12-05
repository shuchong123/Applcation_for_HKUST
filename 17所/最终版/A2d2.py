# ================= 极速版：400×400，向量化实心障碍 =================
import heapq
import numpy as np
import math

class Node:
    def __init__(self, x, y): self.x, self.y = x, y

# ---------- 可调参数 ----------
MAP_SIZE_METERS = 8000
CELL_SIZE       = 20            # 调粗分辨率：400×400
NX = NY = int(MAP_SIZE_METERS // CELL_SIZE)

def world2grid(x, y):
    ix = int(round((x + MAP_SIZE_METERS/2) / CELL_SIZE))
    iy = int(round((y + MAP_SIZE_METERS/2) / CELL_SIZE))
    return (ix, iy) if 0 <= ix < NX and 0 <= iy < NY else None

def grid2world(ix, iy):
    return (ix*CELL_SIZE - MAP_SIZE_METERS/2,
            iy*CELL_SIZE - MAP_SIZE_METERS/2)

# ---------- 向量化实心化 ----------
def rasterize_obstacles(obstacles):
    mask = np.zeros((NX, NY), dtype=bool)
    for x, y in obstacles:
        ij = world2grid(x, y)
        if ij:
            mask[ij] = True

    # 3×3 十字核膨胀（向量化）
    kernel = np.array([[0,1,0],[1,1,1],[0,1,0]], dtype=bool)
    dilated = np.zeros_like(mask)
    dilated[1:-1, 1:-1] = (
        mask[:-2, 1:-1] | mask[1:-1, :-2] | mask[1:-1, 1:-1] |
        mask[1:-1, 2:]  | mask[2:,   1:-1]
    )
    dilated |= mask  # 原有点

    # 向量化 Flood Fill（四连通，起点四个边）
    filled = dilated.copy()
    exterior = np.zeros_like(filled)
    stack = [(0, j) for j in range(NY)] + [(NX-1, j) for j in range(NY)] + \
            [(i, 0) for i in range(NX)] + [(i, NY-1) for i in range(NX)]
    while stack:
        x, y = stack.pop()
        if not (0 <= x < NX and 0 <= y < NY): continue
        if exterior[x, y] or filled[x, y]: continue
        exterior[x, y] = True
        stack.extend([(x+1,y),(x-1,y),(x,y+1),(x,y-1)])

    obstacle_grid = (~exterior).astype(np.uint8)
    return obstacle_grid

# ---------- A* ----------
DX = [-1,-1,-1,0,0,1,1,1]
DY = [-1,0,1,-1,1,-1,0,1]
COST = [math.sqrt(2) if abs(dx)+abs(dy)==2 else 1.0 for dx,dy in zip(DX,DY)]
def heuristic(a, b):
    dx, dy = abs(a[0]-b[0]), abs(a[1]-b[1])
    return max(dx, dy) + (math.sqrt(2)-1)*min(dx, dy)

def astar(start: Node, goal: Node, obstacles):
    grid = rasterize_obstacles(obstacles)

    s = world2grid(start.x, start.y)
    g = world2grid(goal.x,  goal.y)
    # 起点/终点在障碍内→向外扩 1 像素找最近空位
    if grid[s] or grid[g]:
        for di, dj in [(0,0),(1,0),(-1,0),(0,1),(0,-1)]:
            ns = (s[0]+di, s[1]+dj)
            ng = (g[0]+di, g[1]+dj)
            if 0<=ns[0]<NX and 0<=ns[1]<NY and not grid[ns]:
                s = ns; break
        else: return None
        for di, dj in [(0,0),(1,0),(-1,0),(0,1),(0,-1)]:
            ng = (g[0]+di, g[1]+dj)
            if 0<=ng[0]<NX and 0<=ng[1]<NY and not grid[ng]:
                g = ng; break
        else: return None

    open_heap = []
    gscore = np.full((NX, NY), np.inf)
    parent = {}
    gscore[s] = 0
    heapq.heappush(open_heap, (heuristic(s, g), 0, s))

    while open_heap:
        _, gc, (x, y) = heapq.heappop(open_heap)
        if (x, y) == g:
            path = []
            cur = (x, y)
            while cur in parent:
                path.append(grid2world(*cur))
                cur = parent[cur]
            path.append(grid2world(*s))
            return path[::-1]

        for dx, dy, cost in zip(DX, DY, COST):
            nx, ny = x + dx, y + dy
            if 0 <= nx < NX and 0 <= ny < NY and grid[nx, ny] == 0:
                tentative = gc + cost
                if tentative < gscore[nx, ny]:
                    parent[(nx, ny)] = (x, y)
                    gscore[nx, ny] = tentative
                    heapq.heappush(open_heap,
                                   (tentative + heuristic((nx, ny), g),
                                    tentative, (nx, ny)))
    return None