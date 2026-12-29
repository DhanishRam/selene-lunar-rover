"""Companion navigation policies. Pure Python, independent of ROS."""
from heapq import heappop, heappush
from math import atan2, cos, hypot, isfinite, pi, sin, tan, radians

DT = .05
TICK = 50_000_000


def command_is_valid(now, stamp, wall_age, velocity, yaw_rate):
    return (0 < stamp <= now <= stamp+4*TICK and 0 <= wall_age <= .25
            and 0 <= velocity <= .7 and abs(yaw_rate) <= .8)


def terrain_cost(grid):
    """Prior map of the survey. Never reads rover pose or contacts."""
    rows, cols = grid.ny, grid.nx
    costs = [100] * (rows*cols)
    for j in range(1, rows-1):
        for i in range(1, cols-1):
            patch = [grid.z[y][x] for y in range(j-1,j+2) for x in range(i-1,i+2)]
            if not all(map(isfinite, patch)):
                continue
            slope = .5*hypot(patch[5]-patch[3], patch[7]-patch[1])
            if slope < tan(radians(15)):
                costs[j*cols+i] = round(80*slope/tan(radians(15)))
    return costs


def plan(nx, ny, costs, start, goal):
    """Four-connected A* with a nonnegative per-cell grade penalty."""
    def free(p):
        x, y = p
        return 0 <= x < nx and 0 <= y < ny and 0 <= costs[nx*y+x] < 100
    if not free(start) or not free(goal):
        return []
    todo, prev, best = [(0,0,start)], {start:None}, {start:0.}
    while todo:
        _, g, at = heappop(todo)
        if at == goal:
            path = []
            while at is not None:
                path.append(at)
                at = prev[at]
            return list(reversed(path))
        if g > best[at]:
            continue
        x, y = at
        for p in ((x+1,y),(x,y+1),(x-1,y),(x,y-1)):
            if free(p):
                new = g + 1 + costs[p[1]*nx+p[0]]/20
                if new < best.get(p, float('inf')):
                    best[p], prev[p] = new, at
                    h = abs(goal[0]-p[0])+abs(goal[1]-p[1])
                    heappush(todo, (new+h,new,p))
    return []


def follow(path, pose, speed):
    x,y,t = pose
    while path and hypot(path[0][0]-x,path[0][1]-y) < .23:
        path.pop(0)
    if not path:
        return (0.,0.)
    dx, dy = path[0][0]-x, path[0][1]-y
    delta = (atan2(dy,dx)-t+pi) % (2*pi)-pi
    v = min(speed, .75*hypot(dx,dy)) if abs(delta) < .37 else 0.
    return v, max(-.6,min(.6,1.4*delta))


class Localizer:
    """Dead reckoning with complementary landmark correction at receipt."""
    def __init__(self):
        self.stamp = self.last_fix = 0
        self.x = self.y = self.yaw = 0.

    def fix(self, t, x, y):
        if (t <= self.last_fix or not all(map(isfinite,(x,y))) or
                self.stamp and abs(self.stamp-t)>4*TICK):
            return False
        k = .68 if self.last_fix else 1.
        self.x += k*(x-self.x)
        self.y += k*(y-self.y)
        self.last_fix = t
        return True

    def update(self, t, left_rad_s, right_rad_s, gyro):
        if t <= self.stamp or not all(map(isfinite,(left_rad_s,right_rad_s,gyro))):
            return None
        dt = (t-self.stamp)*1e-9 if self.stamp else DT
        self.stamp = t
        if dt > .20:
            self.last_fix = 0
            return None
        speed = .07*(left_rad_s+right_rad_s)
        self.x += speed*dt*cos(self.yaw+.5*dt*gyro)
        self.y += speed*dt*sin(self.yaw+.5*dt*gyro)
        self.yaw += dt*gyro
        if self.last_fix and 0 <= t-self.last_fix <= 25*TICK:
            return self.x, self.y, self.yaw, speed
        return None


def laser(state, costs, nx, ny):
    """31 horizontal beams. The companion scene treats excluded cells as walls."""
    x = state['x']+.18*cos(state['yaw'])
    y = state['y']+.18*sin(state['yaw'])
    for i in range(-15,16):
        angle = state['yaw']+i*pi/30
        c,s = cos(angle),sin(angle)
        for n in range(1,81):
            d = .05*n
            u,v = round(x+d*c),round(y+d*s)
            if not (0 <= u < nx and 0 <= v < ny) or costs[nx*v+u] == 100:
                break
        yield d


def exclude(costs, mask):
    flags = [v for row in mask.z for v in row]
    if len(flags) != len(costs) or any(v not in (0,1) for v in flags):
        raise ValueError('Require binary exclusions matching grid')
    return [100 if flag else cost for cost,flag in zip(costs,flags)]


class Arrival:
    """Hold zero until five successive low-speed samples at the destination."""
    def __init__(self):
        self.still = 0

    def update(self, pose, goal):
        x,y,_,speed = pose
        if hypot(goal[0]-x,goal[1]-y) < .35 and abs(speed) < .02:
            self.still += 1
        else:
            self.still = 0
        return self.still >= 5
