from math import cos, sin, tan, degrees, pi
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

    Minimal patch:
    - Keep the bicycle/Ackermann kinematics already used by Dubins/Hybrid A*.
    - Decouple collision footprint from steering length `l` so shrinking `l`
      no longer secretly shrinks the robot body.
    - Use a simple TurtleBot-like body rectangle for plotting/collision instead
      of a four-wheel car drawing.
    """

    def __init__(self, env, start_pos=None, end_pos=None, l=1, max_phi=pi/5,
                 body_length=0.281, body_width=0.306):
        self.env = env
        self.l = float(l)                  # kinematic wheelbase surrogate
        self.max_phi = pi/2

        # Footprint dimensions in meters. These should represent the actual robot,
        # not scale with `l`.
        self.carl = float(body_length)
        self.carw = float(body_width)

        # Kept only so existing animation code does not break.
        self.whll = 0.0
        self.whlw = 0.0

        self.start_pos = start_pos if start_pos else [0.3, 0.3, 0.0]
        self.end_pos = end_pos if end_pos else [0.3, 0.3, 0.0]

    def random_pos(self):
        """Generate a random collision-free pose."""
        while True:
            x = uniform(self.env.lx * 0.1, self.env.lx * 0.9)
            y = uniform(self.env.ly * 0.1, self.env.ly * 0.9)
            theta = uniform(-pi, pi)
            pos = [x, y, theta]
            if self.is_pos_safe(pos):
                return pos

    def get_params(self, pos, phi):
        """Get turning-circle parameters for a steering command."""
        x, y, theta = pos

        r = self.l / abs(tan(phi))
        d = 1 if phi > 0 else -1
        turn_id = 1 if phi > 0 else 2
        c = transform(x, y, 0, r, theta, turn_id)
        return d, c, r

    def get_car_bounding(self, pos):
        """Get oriented body rectangle used for collision checking.

        The planner previously built a large car-like rectangle from `l`. That
        made changing `l` affect both turning radius and footprint. Here the
        footprint uses fixed body dimensions.
        """
        x, y, theta = pos

        half_l = 0.5 * self.carl
        half_w = 0.5 * self.carw

        self.c1 = transform(x, y, half_l, half_w, theta, 1)
        self.c2 = transform(x, y, half_l, half_w, theta, 2)
        self.c3 = transform(x, y, half_l, half_w, theta, 3)
        self.c4 = transform(x, y, half_l, half_w, theta, 4)

        vertex = [self.c1.tolist(), self.c2.tolist(), self.c4.tolist(), self.c3.tolist()]
        return vertex

    def get_car_state(self, pos, phi=0):
        """Return state for plotting.

        This is intentionally a simple body rectangle + heading arrow. The robot
        is not drawn with steering wheels because the platform is a TurtleBot.
        """
        x, y, theta = pos
        pos = [x, y, theta]
        self.get_car_bounding(pos)

        model = [
            Rectangle(self.c4, self.carl, self.carw, degrees(theta), fc='y', ec='k'),
            Arrow(x, y,
                  0.6 * self.carl * cos(theta),
                  0.6 * self.carl * sin(theta),
                  width=0.05,
                  color='r')
        ]

        return State(pos, model)

    def step(self, pos, phi, m=1, dt=1e-2):
        """Bicycle-model state propagation used by current planner."""
        x, y, theta = pos
        dx = cos(theta)
        dy = sin(theta)
        dtheta = tan(phi) / self.l

        x += m * dt * dx
        y += m * dt * dy
        theta += m * dt * dtheta
        return [x, y, theta]

    def is_pos_safe(self, pos):
        vertex = self.get_car_bounding(pos)
        return self.env.rectangle_safe(vertex)

    def is_route_safe(self, pos, route):
        safe = True
        for goal, phi, m in route:
            while True:
                pos = self.step(pos, phi, m)
                safe = self.is_pos_safe(pos)
                if not safe:
                    break
                if same_point(pos[:2], goal[:2]):
                    pos = goal
                    break
            if not safe:
                break
        return safe

    def get_path(self, pos, route):
        path = []
        last_phi = 0
        for goal, phi, m in route:
            last_phi = phi
            while True:
                path.append(self.get_car_state(pos, phi))
                pos = self.step(pos, phi, m)
                if same_point(pos[:2], goal[:2]):
                    pos = goal
                    break
        path.append(self.get_car_state(pos, last_phi))
        return path
    def get_path(self, pos, route):
        path = []
        last_phi = 0

        for goal, phi, m in route:
            last_phi = phi
            max_steps = 5000

            prev_dist = float("inf")

            for _ in range(max_steps):
                path.append(self.get_car_state(pos, phi))
    
                new_pos = self.step(pos, phi, m)
                dist = ((new_pos[0] - goal[0])**2 + (new_pos[1] - goal[1])**2)**0.5

                if dist < 0.02:
                    pos = goal
                    break

                # if we are moving away after getting close, snap to goal
                if dist > prev_dist and prev_dist < 0.05:
                    pos = goal
                    break

                prev_dist = dist
                pos = new_pos

            else:
                print("WARNING: get_path segment did not converge; snapping to goal")
                pos = goal

        path.append(self.get_car_state(pos, last_phi))
        return path

    def _get_path(self, pos, controls):
        path = []
        last_phi = 0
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

    controls = [
        (pi/8, 1, 150),
        (0, 1, 200)
    ]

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
    ax.set_aspect("equal")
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

    frames = len(path) + 1

    def animate(i):
        _path.set_data(xl[min(i, len(path)-1):], yl[min(i, len(path)-1):])
        sub_carl = carl[:min(i+1, len(path))]
        _carl.set_paths(sub_carl[::4])
        _carl.set_color('m')
        _carl.set_alpha(0.1)

        edgecolor = ['k', 'r']
        facecolor = ['y', 'r']
        _car.set_paths(path[min(i, len(path)-1)].model)
        _car.set_edgecolor(edgecolor)
        _car.set_facecolor(facecolor)
        _car.set_zorder(3)
        return _path, _carl, _car

    animation.FuncAnimation(fig, animate, frames=frames, interval=1,
                            repeat=False, blit=True)
    plt.show()


if __name__ == '__main__':
    main()
