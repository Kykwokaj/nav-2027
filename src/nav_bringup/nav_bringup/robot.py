"""How the sentry answers velocity commands. It follows fleet-2027 ccfc501b, chassis-board/src/nav.rs."""
from collections import deque
import math

SPEED_MAX = 1.5         # m/s, NAV_SPEED_MAX_MPS
TIMEOUT = 0.1           # s, NAV_TIMEOUT
HISTORY = 1.05          # s of yaw the board remembers
HISTORY_GAP = 0.02      # s past the newest yaw that still reads as the newest
STEP = 0.005            # s
RELEASE = 0.01          # m between disc and obstacle that ends a contact


def rotate(angle, x, y):
    c, s = math.cos(angle), math.sin(angle)
    return c * x - s * y, s * x + c * y


class Board:
    """How the gimbal board turns velocity commands into a velocity in the world."""

    def __init__(self, yaw, now, delay):
        self.delay = delay
        self.commands = deque([(-math.inf, (0.0, 0.0))])    # reception time, velocity in map axes
        self.yaws = deque([(now, yaw)])     # base_link's heading, which is the gimbal's. Not wrapped

    def turned(self, now, yaw):
        self.yaws.append((now, yaw))
        while self.yaws[0][0] < now - HISTORY:
            self.yaws.popleft()

    def command(self, now, stamp, vx, vy):
        """Fix a base_link velocity in the world with the yaw at `stamp`, as the board does."""
        speed = math.hypot(vx, vy)
        scale = min(1.0, SPEED_MAX / speed) if speed else 1.0
        yaw = self.yaw_at(stamp)
        # The board cancels the last command when it does not know the heading of the new one.
        velocity = (0.0, 0.0) if yaw is None or not math.isfinite(speed) else rotate(yaw, vx * scale, vy * scale)
        self.commands.append((now, velocity))

    def yaw_at(self, stamp):
        """The yaw at `stamp`, or None outside the history."""
        after = self.yaws[-1]
        if stamp >= after[0]:
            return after[1] if stamp - after[0] <= HISTORY_GAP else None
        for sample in reversed(self.yaws):
            if stamp >= sample[0]:
                part = (stamp - sample[0]) / (after[0] - sample[0])
                return sample[1] + (after[1] - sample[1]) * part
            after = sample
        return None

    def target(self, now):
        """The velocity the chassis works toward: the board's command `delay` ago, if it was fresh."""
        seen = now - self.delay
        while len(self.commands) > 1 and self.commands[1][0] <= seen:
            self.commands.popleft()
        received, velocity = self.commands[0]
        return velocity if 0 <= seen - received <= TIMEOUT else (0.0, 0.0)


class Robot(Board):
    """A disc in the map frame. `yaw` is base_link's heading, which is the gimbal's."""

    def __init__(self, world, pose, now, radius=0.35, delay=0.05, acceleration=3.0, gimbal_rate=0.0):
        super().__init__(pose[2], now, delay)
        self.world, self.radius = world, radius
        self.x, self.y, self.yaw = pose
        self.time = now
        self.acceleration, self.gimbal_rate = acceleration, gimbal_rate
        self.velocity = (0.0, 0.0)          # map axes
        self.contact = False
        self.collisions = 0
        self.clearance = world.clearance(self.x, self.y) - radius

    def advance(self, now):
        while now - self.time > 1e-9:
            self.step(min(STEP, now - self.time))

    def step(self, dt):
        self.time += dt
        self.yaw += self.gimbal_rate * dt       # not wrapped, so the history interpolates
        self.turned(self.time, self.yaw)

        goal = self.target(self.time)
        dvx, dvy = goal[0] - self.velocity[0], goal[1] - self.velocity[1]
        change = math.hypot(dvx, dvy)
        scale = min(1.0, self.acceleration * dt / change) if change else 0.0
        vx, vy = self.velocity[0] + dvx * scale, self.velocity[1] + dvy * scale

        x, y = self.x + vx * dt, self.y + vy * dt
        clearance = self.world.clearance(x, y) - self.radius
        # An obstacle holds the robot, but lets it back out.
        blocked = clearance <= 0 and clearance <= self.clearance and (vx or vy)
        if blocked:
            vx = vy = 0.0
            clearance = self.world.clearance(self.x, self.y) - self.radius
        else:
            self.x, self.y = x, y
        self.velocity, self.clearance = (vx, vy), clearance
        touching = bool(blocked) or clearance <= (RELEASE if self.contact else 0)
        self.collisions += touching and not self.contact
        self.contact = touching
