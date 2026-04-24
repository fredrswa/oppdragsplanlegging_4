#!/usr/bin/env python3
import rospy
import numpy as np
import matplotlib.pyplot as plt
import time
import matplotlib.animation as animation
from math import pi, sqrt, tan
from matplotlib.collections import PatchCollection, LineCollection
from matplotlib.patches import Rectangle
from itertools import product

from utils.astar import Astar
from utils.utils import plot_a_car, get_discretized_thetas, round_theta, same_point
from utils.grid import Grid
from utils.car_patched import SimpleCar
from utils.environment import Environment
from utils.dubins_path import DubinsPath

import src.config as con


class HybridAstar:
    """Hybrid A* search procedure."""
    def __init__(self, car, grid, reverse, unit_theta=pi/120, dt=1e-2,
                 check_dubins=1, goal_pos_tol=0.08, goal_theta_tol=np.deg2rad(60.0)):
        self.car = car
        self.grid = grid
        self.reverse = reverse
        self.unit_theta = unit_theta
        self.dt = dt
        self.check_dubins = check_dubins
        self.goal_pos_tol = goal_pos_tol
        self.goal_theta_tol = goal_theta_tol

        self.start = self.car.start_pos
        self.goal = self.car.end_pos

        self.r = 0.1#self.car.l / tan(self.car.max_phi)
        self.drive_steps = int(sqrt(2) * self.grid.cell_size / self.dt) + 1
        self.arc = self.drive_steps * self.dt
        self.phil = [-self.car.max_phi, 0, self.car.max_phi]
        self.ml = [1, -1]

        self.comb = list(product(self.ml, self.phil)) if reverse else list(product([1], self.phil))

        self.dubins = DubinsPath(self.car)
        self.astar = Astar(self.grid, self.goal[:2])

        self.w1 = 0.95  # weight for astar heuristic
        self.w2 = 0.05  # weight for simple heuristic
        self.w3 = 0.10  # weight for steering-angle change
        self.w4 = 0.10  # weight for turning
        self.w5 = 2.00  # weight for reversing

        self.thetas = get_discretized_thetas(self.unit_theta)

    def construct_node(self, pos):
        theta = round_theta(pos[2] % (2 * pi), self.thetas)
        cell_id = self.grid.to_cell_id(pos[:2])
        return Node(cell_id + [theta], pos)

    def simple_heuristic(self, pos):
        return abs(self.goal[0] - pos[0]) + abs(self.goal[1] - pos[1])

    def astar_heuristic(self, pos):
        h1 = self.astar.search_path(pos[:2]) * self.grid.cell_size
        h2 = self.simple_heuristic(pos[:2])
        return self.w1 * h1 + self.w2 * h2

    def is_goal(self, pos):
        pos_err = np.hypot(pos[0] - self.goal[0], pos[1] - self.goal[1])
        theta_err = abs((pos[2] - self.goal[2] + pi) % (2 * pi) - pi)
        return pos_err < self.goal_pos_tol and theta_err < self.goal_theta_tol

    def get_children(self, node, heu, extra):
        children = []
        for m, phi in self.comb:
            # Avoid immediate oscillation on the same steering angle.
            # Do not ban reverse globally; tight spaces often require it.
            if node.m is not None and node.phi == phi and node.m * m == -1:
                continue

            pos = node.pos
            branch = [m, pos[:2]]
            for _ in range(self.drive_steps):
                pos = self.car.step(pos, phi, m)
                branch.append(pos[:2])

            pos1 = node.pos if m == 1 else pos
            pos2 = pos if m == 1 else node.pos
            if phi == 0:
                safe = self.dubins.is_straight_route_safe(pos1, pos2)
            else:
                d, c, r = self.car.get_params(pos1, phi)
                safe = self.dubins.is_turning_route_safe(pos1, pos2, d, c, r)

            if not safe:
                continue

            child = self.construct_node(pos)
            child.phi = phi
            child.m = m
            child.parent = node
            child.g = node.g + self.arc
            child.g_ = node.g_ + self.arc

            if extra:
                if phi != node.phi:
                    child.g += self.w3 * self.arc
                if phi != 0:
                    child.g += self.w4 * self.arc
                if m == -1:
                    child.g += self.w5 * self.arc

            child.f = child.g + (self.simple_heuristic(child.pos) if heu == 0 else self.astar_heuristic(child.pos))
            children.append([child, branch])

        return children

    def best_final_shot(self, open_, closed_, best, cost, d_route, n=10):
        open_.sort(key=lambda x: x.f)
        for t in range(min(n, len(open_))):
            best_ = open_[t]
            solutions_ = self.dubins.find_tangents(best_.pos, self.goal)
            d_route_, cost_, valid_ = self.dubins.best_tangent(solutions_)
            if valid_ and cost_ + best_.g_ < cost + best.g_:
                best = best_
                cost = cost_
                d_route = d_route_

        if best in open_:
            open_.remove(best)
            closed_.append(best)
        return best, cost, d_route

    def backtracking(self, node):
        route = []
        while node.parent:
            route.append((node.pos, node.phi, node.m))
            node = node.parent
        return list(reversed(route))

    def search_path(self, heu=1, extra=False):
        root = self.construct_node(self.start)
        root.g = 0.0
        root.g_ = 0.0
        root.f = root.g + (self.simple_heuristic(root.pos) if heu == 0 else self.astar_heuristic(root.pos))

        closed_ = []
        open_ = [root]
        count = 0

        if self.is_goal(self.start):
            return [self.car.get_car_state(self.start)], []

        while open_:
            count += 1
            best = min(open_, key=lambda x: x.f)
            open_.remove(best)
            closed_.append(best)

            # Tolerant goal check. This stops the search when the planner reaches
            # a practically acceptable pose instead of requiring an exact final shot.
            if self.is_goal(best.pos):
                route = self.backtracking(best)
                path = self.car.get_path(self.start, route)
                print('Reached goal tolerance')
                print('Total iteration:', count)
                return path, closed_

            if count % self.check_dubins == 0:
                solutions = self.dubins.find_tangents(best.pos, self.goal)
                d_route, cost, valid = self.dubins.best_tangent(solutions)
                if valid:
                    best, cost, d_route = self.best_final_shot(open_, closed_, best, cost, d_route)
                    route = self.backtracking(best) + d_route
                    path = self.car.get_path(self.start, route)
                    cost += best.g_
                    print('Shortest path: {}'.format(round(cost, 2)))
                    print('Total iteration:', count)
                    return path, closed_

            children = self.get_children(best, heu, extra)
            for child, branch in children:
                if child in closed_:
                    continue
                if child not in open_:
                    best.branches.append(branch)
                    open_.append(child)
                elif child.g < open_[open_.index(child)].g:
                    best.branches.append(branch)
                    c = open_[open_.index(child)]
                    p = c.parent
                    for b in p.branches:
                        if same_point(b[-1], c.pos[:2]):
                            p.branches.remove(b)
                            break
                    open_.remove(child)
                    open_.append(child)

        return None, None


def infer_map_size(obs, default_margin=0.02):
    max_x = max((ob[0] + ob[2] for ob in obs), default=5.17)
    max_y = max((ob[1] + ob[3] for ob in obs), default=2.82)
    return max_x + default_margin, max_y + default_margin


def main_hybrid_a(heu, start_pos, end_pos, reverse, extra, grid_on):
    tc = map_grid()
    lx, ly = infer_map_size(tc.obs)
    env = Environment(tc.obs, lx=lx, ly=ly)

    # Keep kinematic length from config, but use a fixed TurtleBot-like footprint.
    car = SimpleCar(env, start_pos, end_pos, l=con.car_l, body_length=0.281, body_width=0.306)
    grid = Grid(env)
    hastar = HybridAstar(car, grid, reverse)

    t = time.time()
    path, closed_ = hastar.search_path(heu, extra)
    print('Total time: {}s'.format(round(time.time() - t, 3)))

    if not path:
        print('No valid path!')
        return None

    path = path[::5] + [path[-1]]

    branches, bcolors = [], []
    for node in closed_:
        for b in node.branches:
            branches.append(b[1:])
            bcolors.append('y' if b[0] == 1 else 'b')

    xl, yl, carl = [], [], []
    for state in path:
        xl.append(state.pos[0])
        yl.append(state.pos[1])
        carl.append(state.model[0])

    dt_s = 25
    path_waypoints = []
    for k in range(0, len(path), dt_s):
        path_waypoints.append([path[k].pos[0], path[k].pos[1]])

    last_pt = [path[-1].pos[0], path[-1].pos[1]]
    if len(path_waypoints) == 0 or path_waypoints[-1] != last_pt:
        path_waypoints.append(last_pt)

    global WAYPOINTS
    WAYPOINTS = np.array(path_waypoints)
    rospy.logwarn(f"WAYPOINTS: {WAYPOINTS}")

    start_state = car.get_car_state(car.start_pos)
    end_state = car.get_car_state(car.end_pos)

    fig, ax = plt.subplots(figsize=(6, 6))
    ax.set_xlim(0, env.lx)
    ax.set_ylim(0, env.ly)
    ax.set_aspect("equal")

    if grid_on:
        ax.set_xticks(np.arange(0, env.lx, grid.cell_size))
        ax.set_yticks(np.arange(0, env.ly, grid.cell_size))
        ax.set_xticklabels([])
        ax.set_yticklabels([])
        ax.tick_params(length=0)
        plt.grid(which='both')
    else:
        ax.set_xticks([])
        ax.set_yticks([])

    for ob in env.obs:
        ax.add_patch(Rectangle((ob.x, ob.y), ob.w, ob.h, fc='gray', ec='k'))

    ax.plot(car.start_pos[0], car.start_pos[1], 'ro', markersize=6)
    ax = plot_a_car(ax, end_state.model)
    ax = plot_a_car(ax, start_state.model)

    _branches = LineCollection([], linewidth=1)
    ax.add_collection(_branches)
    _path, = ax.plot([], [], color='lime', linewidth=2)
    _carl = PatchCollection([])
    ax.add_collection(_carl)
    _path1, = ax.plot([], [], color='w', linewidth=2)
    _car = PatchCollection([])
    ax.add_collection(_car)

    frames = len(branches) + len(path) + 1
    return WAYPOINTS

    def init():
        _branches.set_paths([])
        _path.set_data([], [])
        _carl.set_paths([])
        _path1.set_data([], [])
        _car.set_paths([])
        return _branches, _path, _carl, _path1, _car

    def animate(i):
        edgecolor = ['k', 'r']
        facecolor = ['y', 'r']
        if i < len(branches):
            _branches.set_paths(branches[:i+1])
            _branches.set_color(bcolors)
        else:
            _branches.set_paths(branches)
            j = i - len(branches)
            _path.set_data(xl[min(j, len(path)-1):], yl[min(j, len(path)-1):])
            sub_carl = carl[:min(j+1, len(path))]
            _carl.set_paths(sub_carl[::4])
            _carl.set_edgecolor('k')
            _carl.set_facecolor('m')
            _carl.set_alpha(0.1)
            _carl.set_zorder(3)
            _path1.set_data(xl[:min(j+1, len(path))], yl[:min(j+1, len(path))])
            _path1.set_zorder(3)
            _car.set_paths(path[min(j, len(path)-1)].model)
            _car.set_edgecolor(edgecolor)
            _car.set_facecolor(facecolor)
            _car.set_zorder(3)
        return _branches, _path, _carl, _path1, _car

    animation.FuncAnimation(fig, animate, init_func=init, frames=frames,
                            interval=1, repeat=True, blit=True)
    plt.show()


class Node:
    def __init__(self, grid_pos, pos):
        self.grid_pos = grid_pos
        self.pos = pos
        self.g = None
        self.g_ = None
        self.f = None
        self.parent = None
        self.phi = 0
        self.m = None
        self.branches = []

    def __eq__(self, other):
        return self.grid_pos == other.grid_pos

    def __hash__(self):
        return hash(tuple(self.grid_pos))


class map_grid:
    def __init__(self):
        self.lx = 5.0
        self.ly = 2.0
        self.start_pos2 = [0.2, 0.2, 0.0]
        self.end_pos2 = [4.2, 1.5, 0.0]
        self.obs = con.obs
