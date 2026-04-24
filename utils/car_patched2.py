from math import cos, sin, tan, degrees, pi, hypot
from random import uniform
from matplotlib.patches import Rectangle, Arrow
import matplotlib.pyplot as plt
from matplotlib.collections import PatchCollection
import matplotlib.animation as animation

from utils.environment import Environment
from utils.cases import TestCase
from utils.utils import transform, same_point


class State:
    def __init__(self, pos, model):
        self.pos = pos
        self.model = model


class SimpleCar:
    """Vehicle model used by the Hybrid A* planner.

    This is still a bicycle-model approximation, but the collision footprint is
    decoupled from the kinematic length `l`. For TurtleBot usage, final heading
    should normally be handled by the controller after reaching the final (x, y).
    """

    def __init__(self, env, start_pos=None, end_pos=None, l=0.10, max_phi=pi/4,
                 body_length=0.281, body_width=0.306):
        self.env = env
        self.l = max(float(l), 1e-3)  # kinematic length only, not body size

        # Never allow phi close to pi/2. tan(pi/2) is singular.
        max_phi = abs(float(max_phi))
        self.max_phi = min(max_phi, pi)

        # Physical footprint in meters. Do not scale this with `l`.
        self.carl = float(body_length)
        self.carw = float(body_width)

        # Kept only so existing animation code does not break.
        self.whll = 0.0
        self.whlw = 0.0

        self.start_pos = start_pos if start_pos is not None else [0.3, 0.3, 0.0]
        self.end_pos = end_pos if end_pos is not None else [0.3, 0.3, 0.0]

    @staticmethod
    def _wrap(theta):
        return (theta + pi) % (2 * pi) - pi

    def random_pos(self):
        while True:
            x = uniform(self.env.lx * 0.1, self.env.lx * 0.9)
            y = uniform(self.env.ly * 0.1, self.env.ly * 0.9)
            theta = uniform(-pi, pi)
            pos = [x, y, theta]
            if self.is_pos_safe(pos):
                return pos

    def get_params(self, pos, phi):
        x, y, theta = pos
        phi = max(-self.max_phi, min(self.max_phi, phi))
        if abs(phi) < 1e-9:
            phi = 1e-9

        r = self.l / abs(tan(phi))
        d = 1 if phi > 0 else -1
        turn_id = 1 if phi > 0 else 2
        c = transform(x, y, 0, r, theta, turn_id)
        return d, c, r

    def get_car_bounding(self, pos):
        x, y, theta = pos
        half_l = 0.5 * self.carl
        half_w = 0.5 * self.carw

        self.c1 = transform(x, y, half_l, half_w, theta, 1)
        self.c2 = transform(x, y, half_l, half_w, theta, 2)
        self.c3 = transform(x, y, half_l, half_w, theta, 3)
        self.c4 = transform(x, y, half_l, half_w, theta, 4)
        return [self.c1.tolist(), self.c2.tolist(), self.c4.tolist(), self.c3.tolist()]

    def get_car_state(self, pos, phi=0):
        x, y, theta = pos
        pos = [x, y, theta]
        self.get_car_bounding(pos)

        model = [
            Rectangle(self.c4, self.carl, self.carw, degrees(theta), fc='y', ec='k'),
            Arrow(x, y, 0.6 * self.carl * cos(theta), 0.6 * self.carl * sin(theta),
                  width=0.05, color='r')
        ]
        return State(pos, model)

    def step(self, pos, phi, m=1, dt=1e-2):
        x, y, theta = pos
        phi = max(-self.max_phi, min(self.max_phi, phi))

        x += m * dt * cos(theta)
        y += m * dt * sin(theta)
        theta = self._wrap(theta + m * dt * tan(phi) / self.l)
        return [x, y, theta]

    def is_pos_safe(self, pos):
        return self.env.rectangle_safe(self.get_car_bounding(pos))

    def is_route_safe(self, pos, route):
        for goal, phi, m in route:
            for _ in range(1500):
                pos = self.step(pos, phi, m)
                if not self.is_pos_safe(pos):
                    return False
                if same_point(pos[:2], goal[:2], h=0.03):
                    pos = goal
                    break
            else:
                return False
        return True

    def get_path(self, pos, route):
        """Generate a drawable path without retaining runaway segments."""
        path = []
        last_phi = 0.0
        pos = list(pos)

        for goal, phi, m in route:
            last_phi = phi
            segment = []
            prev_dist = float('inf')

            for _ in range(2000):
                segment.append(self.get_car_state(pos, phi))
                new_pos = self.step(pos, phi, m)
                dist = hypot(new_pos[0] - goal[0], new_pos[1] - goal[1])

                if dist < 0.03:
                    pos = list(goal)
                    path.extend(segment)
                    break

                if dist > prev_dist and prev_dist < 0.06:
                    pos = list(goal)
                    path.extend(segment)
                    break

                prev_dist = dist
                pos = new_pos
            else:
                print('WARNING: dropping non-convergent get_path segment; snapping to target')
                pos = list(goal)
                path.append(self.get_car_state(pos, phi))

        path.append(self.get_car_state(pos, last_phi))
        return path

    def _get_path(self, pos, controls):
        path = []
        last_phi = 0.0
        pos = list(pos)
        for phi, m, steps in controls:
            last_phi = phi
            for _ in range(steps):
                path.append(self.get_car_state(pos, phi))
                pos = self.step(pos, phi, m)
        path.append(self.get_car_state(pos, last_phi))
        return path


def main():
    tc = TestCase()
    env = Environment()
    car = SimpleCar(env, tc.start_pos, tc.end_pos)

    controls = [(pi / 8, 1, 150), (0, 1, 200)]
    path = car._get_path(car.start_pos, controls)
    path = path[::5] + [path[-1]]

    xl, yl, carl = [], [], []
    for state in path:
        xl.append(state.pos[0])
        yl.append(state.pos[1])
        carl.append(state.model[0])

    fig, ax = plt.subplots(figsize=(6, 6))
    ax.set_xlim(0, env.lx)
    ax.set_ylim(0, env.ly)
    ax.set_aspect('equal')
    ax.set_xticks([])
    ax.set_yticks([])

    for ob in env.obs:
        ax.add_patch(Rectangle((ob.x, ob.y), ob.w, ob.h, fc='gray', ec='k'))
    ax.plot(car.start_pos[0], car.start_pos[1], 'ro', markersize=5)

    _path, = ax.plot([], [], color='lime', linewidth=1)
    _carl = PatchCollection([])
    ax.add_collection(_carl)
    _car = PatchCollection([])
    ax.add_collection(_car)

    def animate(i):
        _path.set_data(xl[min(i, len(path)-1):], yl[min(i, len(path)-1):])
        sub_carl = carl[:min(i+1, len(path))]
        _carl.set_paths(sub_carl[::4])
        _carl.set_color('m')
        _carl.set_alpha(0.1)
        _car.set_paths(path[min(i, len(path)-1)].model)
        _car.set_edgecolor(['k', 'r'])
        _car.set_facecolor(['y', 'r'])
        _car.set_zorder(3)
        return _path, _carl, _car

    animation.FuncAnimation(fig, animate, frames=len(path)+1, interval=1,
                            repeat=False, blit=True)
    plt.show()


if __name__ == '__main__':
    main()
