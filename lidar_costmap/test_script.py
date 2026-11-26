"""Fake LiDAR + costmap checker for the simulation testbench (PLAN.md Phase 4).

Start the costmap first, then run the tests:
    ros2 launch lidar_costmap sim_testbench.launch.py
    ros2 run lidar_costmap test_script
    ros2 run lidar_costmap test_script --ros-args -p scenario:=single_obstacle -p interactive:=true

Parameters:
    scenario     'all' (default) or one name from SCENARIO_ORDER
    interactive  false (default); true = pause after each scenario for an RViz screenshot
    scan_rate    fake LiDAR rate in Hz (default 7.5, measured on the real A1)
    num_beams    beams per scan (default 1080, as recorded from the real A1)
    noise_pct    Gaussian range noise, % of range (default 0)
    results_dir  where results_<timestamp>.md is saved (default ~/ros_ws/src/lidar_costmap/results)

Timing rule: every wait and rate measurement here uses time.monotonic() / time.sleep() and
message arrival times, never ROS time or header stamps. On the dev WSL2 machine the wall clock
(which ROS time follows) is stepped forward ~1-3 s every ~35 s; the monotonic clock never jumps,
and it still counts through real stalls, so real problems are not hidden. See PLAN.md 4.3.
"""

import datetime
import math
import os
import random
import sys
import threading
import time

from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

# ---------------------------------------------------------------------------
# Fake LiDAR settings (match the recorded real A1 message, PLAN.md 4.1)
# ---------------------------------------------------------------------------
ANGLE_MIN = -math.pi
ANGLE_MAX = math.pi
RANGE_MIN = 0.05
RANGE_MAX = 12.0
HIT_INTENSITY = 47.0
OBSTACLE_RADIUS = 0.10  # m, every circle obstacle

# ---------------------------------------------------------------------------
# Checker settings (interface contract, CLAUDE.md)
# ---------------------------------------------------------------------------
COSTMAP_TOPIC = '/local_costmap/costmap'
SETTLE_TIME = 2.0          # s to wait after switching scenario (~10 costmap updates)
RATE_MESSAGES = 10         # messages used for the rate check
EXPECTED_RATE = 5.0        # Hz
RATE_TOLERANCE = 0.10      # +-10 %
EXPECTED_FRAME = 'odom'
EXPECTED_RESOLUTION = 0.05
EXPECTED_CELLS = 60
LETHAL = 100
CLOCK_JUMP_NOTE = 0.5      # s; wall-clock jumps larger than this are listed as notes


# ---------------------------------------------------------------------------
# Geometry: obstacles and ray casting (shared by the fake LiDAR and the checks)
# ---------------------------------------------------------------------------
def circle(x, y):
    """Return a circular obstacle (radius OBSTACLE_RADIUS) centred at (x, y)."""
    return {'type': 'circle', 'center': (x, y)}


def wall(x1, y1, x2, y2):
    """Return a straight wall from (x1, y1) to (x2, y2)."""
    return {'type': 'wall', 'p1': (x1, y1), 'p2': (x2, y2)}


def ray_circle(angle, center, radius):
    """Distance along a ray from the origin to the near side of a circle (inf if missed)."""
    dx, dy = math.cos(angle), math.sin(angle)
    cx, cy = center
    along = dx * cx + dy * cy  # distance along the ray to the point closest to the centre
    disc = along * along - (cx * cx + cy * cy - radius * radius)
    if disc < 0:
        return math.inf
    t = along - math.sqrt(disc)
    return t if t > 0 else math.inf


def ray_segment(angle, p1, p2):
    """Distance along a ray from the origin to a line segment p1-p2 (inf if missed)."""
    dx, dy = math.cos(angle), math.sin(angle)
    ex, ey = p2[0] - p1[0], p2[1] - p1[1]
    denom = dx * ey - dy * ex  # cross(ray, segment); 0 means parallel
    if abs(denom) < 1e-12:
        return math.inf
    t = (p1[0] * ey - p1[1] * ex) / denom   # distance along the ray
    s = (p1[0] * dy - p1[1] * dx) / denom   # position along the segment (0..1)
    if t > 0 and 0.0 <= s <= 1.0:
        return t
    return math.inf


def ray_range(angle, obstacles):
    """Range of the nearest obstacle hit by a beam at this angle (inf if nothing is hit)."""
    nearest = math.inf
    for obs in obstacles:
        if obs['type'] == 'circle':
            r = ray_circle(angle, obs['center'], OBSTACLE_RADIUS)
        else:
            r = ray_segment(angle, obs['p1'], obs['p2'])
        nearest = min(nearest, r)
    return nearest if nearest <= RANGE_MAX else math.inf


def angle_increment(num_beams):
    """Both +-pi endpoints are included, as in the real driver's message."""
    return (ANGLE_MAX - ANGLE_MIN) / (num_beams - 1)


def beam_angles(num_beams):
    inc = angle_increment(num_beams)
    return [ANGLE_MIN + i * inc for i in range(num_beams)]


def hit_point_toward(target, obstacles, num_beams):
    """Where the beam closest to the direction of `target` hits (the point the costmap marks)."""
    inc = angle_increment(num_beams)
    i = round((math.atan2(target[1], target[0]) - ANGLE_MIN) / inc)
    i = max(0, min(num_beams - 1, i))
    angle = ANGLE_MIN + i * inc
    r = ray_range(angle, obstacles)
    return (r * math.cos(angle), r * math.sin(angle))


def all_hit_points(obstacles, num_beams):
    """Every point where some beam hits an obstacle."""
    points = []
    for angle in beam_angles(num_beams):
        r = ray_range(angle, obstacles)
        if math.isfinite(r):
            points.append((r * math.cos(angle), r * math.sin(angle)))
    return points


# ---------------------------------------------------------------------------
# Scenarios (PLAN.md 4.2). Positions in metres in the laser frame (= odom on the bench).
# 'targets' are the directions whose beam hit points must be lethal.
# ---------------------------------------------------------------------------
SCENARIOS = {
    'empty': {'obstacles': [], 'targets': []},
    'single_obstacle': {'obstacles': [circle(1.10, 0.0)], 'targets': [(1.10, 0.0)]},
    'two_close': {'obstacles': [circle(1.10, 0.30), circle(1.10, -0.30)],
                  'targets': [(1.10, 0.30), (1.10, -0.30)]},
    'wall': {'obstacles': [wall(1.00, -0.75, 1.00, 0.75)],
             'targets': [(1.00, -0.50), (1.00, 0.0), (1.00, 0.50)]},
    'four_directions': {'obstacles': [circle(1.10, 0.0), circle(0.0, 1.10),
                                      circle(-1.10, 0.0), circle(0.0, -1.10)],
                        'targets': [(1.10, 0.0), (0.0, 1.10), (-1.10, 0.0), (0.0, -1.10)]},
    'removal': {'obstacles': [circle(1.10, 0.0)], 'targets': [(1.10, 0.0)]},
}
SCENARIO_ORDER = ['empty', 'single_obstacle', 'two_close', 'wall', 'four_directions', 'removal']


# ---------------------------------------------------------------------------
# Costmap grid helpers (PLAN.md 4.3)
# ---------------------------------------------------------------------------
def world_to_cell(grid, x, y):
    """(col, row) of the cell containing (x, y), or None if outside the grid."""
    info = grid.info
    col = math.floor((x - info.origin.position.x) / info.resolution)
    row = math.floor((y - info.origin.position.y) / info.resolution)
    if 0 <= col < info.width and 0 <= row < info.height:
        return col, row
    return None


def cell_value(grid, x, y):
    cell = world_to_cell(grid, x, y)
    if cell is None:
        return None
    col, row = cell
    return grid.data[row * grid.info.width + col]


def max_3x3(grid, x, y):
    """Highest cost in the 3x3 cells around (x, y): the '+-1 cell' tolerance."""
    cell = world_to_cell(grid, x, y)
    if cell is None:
        return None
    col, row = cell
    best = -1
    for r in range(row - 1, row + 2):
        for c in range(col - 1, col + 2):
            if 0 <= c < grid.info.width and 0 <= r < grid.info.height:
                best = max(best, grid.data[r * grid.info.width + c])
    return best


def cell_centres(grid):
    """Yield (x, y, value) for every cell."""
    info = grid.info
    for row in range(info.height):
        for col in range(info.width):
            x = info.origin.position.x + (col + 0.5) * info.resolution
            y = info.origin.position.y + (row + 0.5) * info.resolution
            yield x, y, grid.data[row * info.width + col]


def fmt_point(p):
    return f'({p[0]:.2f}, {p[1]:.2f})'


# ---------------------------------------------------------------------------
# ROS node: fake LiDAR publisher + costmap subscriber
# ---------------------------------------------------------------------------
class TestBench(Node):

    def __init__(self):
        super().__init__('test_script')
        self.scenario = self.declare_parameter('scenario', 'all').value
        self.interactive = self.declare_parameter('interactive', False).value
        self.scan_rate = float(self.declare_parameter('scan_rate', 7.5).value)
        self.num_beams = int(self.declare_parameter('num_beams', 1080).value)
        self.noise_pct = float(self.declare_parameter('noise_pct', 0.0).value)
        self.results_dir = os.path.expanduser(self.declare_parameter(
            'results_dir', '~/ros_ws/src/lidar_costmap/results').value)

        self.obstacles = []          # current scenario, read by the scan timer
        self.lock = threading.Lock()
        self.latest_grid = None
        self.grid_count = 0
        self.arrivals = []           # monotonic arrival times of the first RATE_MESSAGES grids
        self.clock_offset = None     # time.time() - time.monotonic(), to spot wall-clock jumps
        self.clock_jumps = []

        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10)
        self.create_timer(1.0 / self.scan_rate, self.publish_scan)
        self.create_subscription(OccupancyGrid, COSTMAP_TOPIC, self.on_costmap, 10)
        self.start = time.monotonic()

    # ----- fake LiDAR (PLAN.md 4.1) -----
    def publish_scan(self):
        obstacles = self.obstacles
        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'laser'
        msg.angle_min = ANGLE_MIN
        msg.angle_max = ANGLE_MAX
        msg.angle_increment = angle_increment(self.num_beams)
        msg.scan_time = 1.0 / self.scan_rate
        msg.time_increment = msg.scan_time / self.num_beams
        msg.range_min = RANGE_MIN
        msg.range_max = RANGE_MAX
        ranges, intensities = [], []
        for angle in beam_angles(self.num_beams):
            r = ray_range(angle, obstacles)
            if math.isfinite(r) and self.noise_pct > 0:
                r = r * (1.0 + random.gauss(0.0, self.noise_pct / 100.0))
            ranges.append(r)
            intensities.append(HIT_INTENSITY if math.isfinite(r) else 0.0)
        msg.ranges = ranges
        msg.intensities = intensities
        self.scan_pub.publish(msg)

    # ----- costmap subscriber (PLAN.md 4.3) -----
    def on_costmap(self, msg):
        now = time.monotonic()
        offset = time.time() - now
        with self.lock:
            self.latest_grid = msg
            self.grid_count += 1
            # One extra message: the first one is skipped in the rate check (see interface_checks).
            if len(self.arrivals) < RATE_MESSAGES + 1:
                self.arrivals.append(now)
            if self.clock_offset is not None and abs(offset - self.clock_offset) > CLOCK_JUMP_NOTE:
                self.clock_jumps.append((now - self.start, offset - self.clock_offset))
            self.clock_offset = offset

    def grid(self):
        with self.lock:
            return self.latest_grid, self.grid_count

    def set_scenario(self, obstacles):
        self.obstacles = list(obstacles)


# ---------------------------------------------------------------------------
# Test runner (runs in the main thread while ROS spins in the background)
# ---------------------------------------------------------------------------
class Runner:

    def __init__(self, node):
        self.node = node
        self.rows = []  # (check, expected, measured, passed)

    def record(self, check, expected, measured, passed):
        self.rows.append((check, expected, measured, passed))
        self.node.get_logger().info(f"{'PASS' if passed else 'FAIL'}: {check}: {measured}")

    def settle(self, seconds=SETTLE_TIME):
        """Wait (monotonic), then return the newest costmap if one arrived meanwhile."""
        _, count_before = self.node.grid()
        time.sleep(seconds)
        grid, count_after = self.node.grid()
        return grid if count_after > count_before else None

    def pause(self, name):
        if self.node.interactive:
            input(f'{name}: take RViz screenshot, then press Enter...')

    # ----- interface checks, once at start -----
    def interface_checks(self):
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline and len(self.node.arrivals) < RATE_MESSAGES + 1:
            time.sleep(0.05)
        grid, count = self.node.grid()
        self.record('costmap received', f'OccupancyGrid on {COSTMAP_TOPIC}',
                    f'{count} messages' if grid else 'none within 10 s', grid is not None)
        if grid is None:
            return False

        # Skip the first message: it can arrive late while the subscription is still
        # connecting, which makes the first interval look short.
        arrivals = list(self.node.arrivals)[1:]
        lo, hi = EXPECTED_RATE * (1 - RATE_TOLERANCE), EXPECTED_RATE * (1 + RATE_TOLERANCE)
        if len(arrivals) >= 2:
            rate = (len(arrivals) - 1) / (arrivals[-1] - arrivals[0])
            gaps = [b - a for a, b in zip(arrivals, arrivals[1:])]
            measured = (f'{rate:.2f} Hz over {len(arrivals)} msgs '
                        f'(intervals {min(gaps):.3f}-{max(gaps):.3f} s)')
        else:
            rate, measured = 0.0, f'only {len(arrivals)} msgs in 10 s'
        self.record('rate', f'{EXPECTED_RATE:.1f} Hz +-10% ({lo:.1f}-{hi:.1f})', measured,
                    lo <= rate <= hi)

        info = grid.info
        self.record('frame_id', EXPECTED_FRAME, grid.header.frame_id,
                    grid.header.frame_id == EXPECTED_FRAME)
        self.record('resolution', f'{EXPECTED_RESOLUTION} m', f'{info.resolution:.4f} m',
                    abs(info.resolution - EXPECTED_RESOLUTION) < 1e-6)
        self.record('width x height', f'{EXPECTED_CELLS} x {EXPECTED_CELLS}',
                    f'{info.width} x {info.height}',
                    info.width == EXPECTED_CELLS and info.height == EXPECTED_CELLS)
        bad = [v for v in grid.data if not (v == -1 or 0 <= v <= 100)]
        self.record('cell values', '-1 or 0..100', f'{len(bad)} invalid of {len(grid.data)}',
                    not bad)
        return True

    # ----- scenario checks -----
    def check_lethal(self, name, grid, points):
        for p in points:
            v = max_3x3(grid, *p) if grid else None
            self.record(f'{name}: lethal at hit {fmt_point(p)}', '100 (+-1 cell)',
                        'no costmap' if grid is None else ('outside grid' if v is None else v),
                        v == LETHAL)

    def run_scenario(self, name):
        node = self.node
        obstacles = SCENARIOS[name]['obstacles']
        hits = [hit_point_toward(t, obstacles, node.num_beams)
                for t in SCENARIOS[name]['targets']]

        if name == 'removal':
            self.run_removal(hits[0], obstacles)
            return

        node.set_scenario(obstacles)
        grid = self.settle()
        if grid is None:
            self.record(f'{name}: costmap updated', 'new message', 'none in 2 s', False)
            return

        if name == 'empty':
            lethal = sum(1 for v in grid.data if v == LETHAL)
            self.record('empty: no lethal cells', '0 cells == 100', f'{lethal} cells', lethal == 0)

        self.check_lethal(name, grid, hits)

        if name == 'single_obstacle':
            h = hits[0]
            dist = math.hypot(*h)
            p = (h[0] - 0.35 * h[0] / dist, h[1] - 0.35 * h[1] / dist)  # 0.35 m toward the laser
            v = cell_value(grid, *p)
            self.record(f'single_obstacle: inflated at {fmt_point(p)} (0.35 m from hit)',
                        '1-98', v, v is not None and 1 <= v <= 98)
            # "Far" means > 0.60 m from every beam hit on the obstacle, not only the centre beam:
            # the whole near face of the circle is lethal and inflates.
            all_hits = all_hit_points(obstacles, node.num_beams)
            far = [v for x, y, v in cell_centres(grid)
                   if min(math.hypot(x - hx, y - hy) for hx, hy in all_hits) > 0.60]
            nonzero = [v for v in far if v != 0]
            self.record('single_obstacle: cells > 0.60 m from obstacle hits are free',
                        '0', f'{len(nonzero)} of {len(far)} non-zero'
                        + (f' (max {max(nonzero)})' if nonzero else ''), not nonzero)

        if name == 'two_close':
            v = cell_value(grid, 1.00, 0.0)
            self.record('two_close: midpoint (1.00, 0.00) inflated', '>= 1', v,
                        v is not None and v >= 1)

        self.pause(name)

    def run_removal(self, hit, obstacles):
        node = self.node
        node.set_scenario(obstacles)
        grid = self.settle(3.0)
        self.check_lethal('removal (obstacle on, 3 s)', grid, [hit])

        node.set_scenario([])
        start = time.monotonic()
        cleared_after = None
        while time.monotonic() - start < 3.0:
            time.sleep(0.1)
            grid, _ = node.grid()
            if grid is not None and max_3x3(grid, *hit) == 0:
                cleared_after = time.monotonic() - start
                break
        self.record(f'removal: cell at {fmt_point(hit)} cleared after obstacle removed',
                    '0 (+-1 cell) within 3 s',
                    f'cleared after {cleared_after:.1f} s' if cleared_after is not None
                    else 'still occupied after 3 s', cleared_after is not None)
        self.pause('removal')

    # ----- results -----
    def report(self):
        failed = sum(1 for row in self.rows if not row[3])
        stamp = datetime.datetime.now()
        lines = [
            f'# Costmap test results {stamp:%Y-%m-%d %H:%M:%S}',
            '',
            f'scenario={self.node.scenario}, scan_rate={self.node.scan_rate} Hz, '
            f'num_beams={self.node.num_beams}, noise_pct={self.node.noise_pct}',
            '',
            '| # | check | expected | measured | result |',
            '|---|---|---|---|---|',
        ]
        for i, (check, expected, measured, passed) in enumerate(self.rows, 1):
            result = 'PASS' if passed else 'FAIL'
            lines.append(f'| {i} | {check} | {expected} | {measured} | {result} |')
        lines.append('')
        if self.node.clock_jumps:
            lines.append('Notes (not failures): wall-clock jumps seen; timing above uses the '
                         'monotonic clock, so it is unaffected:')
            for t, jump in self.node.clock_jumps:
                lines.append(f'- wall clock jumped {jump:+.2f} s at t = {t:.1f} s')
            lines.append('')
        lines.append('ALL TESTS PASSED' if failed == 0 else f'{failed} TESTS FAILED')
        text = '\n'.join(lines)
        print('\n' + text)

        os.makedirs(self.node.results_dir, exist_ok=True)
        path = os.path.join(self.node.results_dir, f'results_{stamp:%Y%m%d_%H%M%S}.md')
        with open(path, 'w') as f:
            f.write(text + '\n')
        print(f'\nSaved to {path}')
        return 0 if failed == 0 else 1

    def run(self):
        name = self.node.scenario
        if name != 'all' and name not in SCENARIOS:
            self.node.get_logger().error(
                f"unknown scenario '{name}'; use 'all' or one of {SCENARIO_ORDER}")
            return 1
        if self.interface_checks():
            for scenario in (SCENARIO_ORDER if name == 'all' else [name]):
                self.node.get_logger().info(f'--- scenario: {scenario}')
                self.run_scenario(scenario)
        return self.report()


def main():
    rclpy.init()
    node = TestBench()
    # ROS spins in a background thread so scans keep publishing while the main thread waits.
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    code = 1
    try:
        code = Runner(node).run()
    except KeyboardInterrupt:
        print('\nInterrupted.')
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
