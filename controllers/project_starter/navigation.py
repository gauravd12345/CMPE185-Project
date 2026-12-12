from __future__ import annotations
 
from math import atan2, cos, hypot, inf, isfinite, pi, sin
 
from odometry import Pose2D, wrap_angle
 
class WaypointFollower:
    def __init__(
        self,
        cruise_speed: float,
        slowdown_distance: float,
        minimum_drive_speed: float,
        rotate_enter_heading_error: float,
        rotate_exit_heading_error: float,
        gain_heading: float,
        maximum_angular_speed: float,
    ) -> None:
        self.cruise_speed = cruise_speed
        self.slowdown_distance = max(0.01, slowdown_distance)
        self.minimum_drive_speed = max(0.0, min(minimum_drive_speed, cruise_speed))
        self.rotate_enter_heading_error = rotate_enter_heading_error
        self.rotate_exit_heading_error = rotate_exit_heading_error
        self.gain_heading = gain_heading
        self.maximum_angular_speed = maximum_angular_speed
 
        self.rotating = False
        self.state = "drive"
        self.last_distance = 0.0
        self.last_heading_error = 0.0
 
    @staticmethod
    def distance_to(pose: Pose2D, target: tuple[float, float]) -> float:
        return hypot(target[0] - pose.x, target[1] - pose.y)
 
    def command(self, pose: Pose2D, target: tuple[float, float]) -> tuple[float, float]:
        distance = self.distance_to(pose, target)
        desired_heading = atan2(target[1] - pose.y, target[0] - pose.x)
        heading_error = wrap_angle(desired_heading - pose.theta)
 
        self.last_distance = distance
        self.last_heading_error = heading_error
 
        if self.rotating:
            if abs(heading_error) <= self.rotate_exit_heading_error:
                self.rotating = False
        elif abs(heading_error) >= self.rotate_enter_heading_error:
            self.rotating = True
 
        angular_speed = max(
            -self.maximum_angular_speed,
            min(self.maximum_angular_speed, self.gain_heading * heading_error),
        )
 
        if self.rotating:
            self.state = "rotate"
            return 0.0, angular_speed
 
        self.state = "drive"
        alignment = max(0.0, cos(heading_error))
        distance_scale = min(1.0, distance / self.slowdown_distance)
        approach_speed = max(self.minimum_drive_speed, self.cruise_speed * distance_scale)
        return approach_speed * alignment, angular_speed
 
def robot_points_to_world(points_robot, pose):
    c, s = cos(pose.theta), sin(pose.theta)
    return [
        (pose.x + c * x - s * y, pose.y + s * x + c * y)
        for x, y in points_robot
    ]
 
 
def split_scan(scan_points_robot, pose, grid, tol_cells: int = 1):
    mapped, unmapped = [], []
    world_points = robot_points_to_world(scan_points_robot, pose)
 
    for (x, y), (wx, wy) in zip(scan_points_robot, world_points):
        row, col = grid.world_to_cell(wx, wy)
        near_wall = False
        for dr in range(-tol_cells, tol_cells + 1):
            for dc in range(-tol_cells, tol_cells + 1):
                if grid.occupied(row + dr, col + dc):
                    near_wall = True
                    break
            if near_wall:
                break
        (mapped if near_wall else unmapped).append((x, y))
 
    return mapped, unmapped
 
 
class OverlayGrid:
    """Static planning grid plus a temporary set of blocked cells."""
 
    def __init__(self, base) -> None:
        self.base = base
        self.extra: set[tuple[int, int]] = set()
 
    def __getattr__(self, name):          # world_to_cell, cell_to_world, ...
        return getattr(self.base, name)
 
    def occupied(self, row: int, col: int) -> bool:
        return (row, col) in self.extra or self.base.occupied(row, col)
 
    def clear(self) -> None:
        self.extra.clear()
 
    def add_world_points(self, points_world, radius_cells: int = 0,
                         keep_clear_of=None, keep_clear_radius: float = 0.15) -> None:
        """Mark the cell under each world point (plus ``radius_cells`` of padding).
 
        Default padding is 0: the static grid is already inflated, and padding
        the 0.45 m blocker by another 0.1 m cell would close the 0.33 m lanes
        beside it in the central corridor.
 
        ``keep_clear_of`` = (x, y): cells within ``keep_clear_radius`` of the
        robot are never added, so the planner's start cell stays free.
        """
        for wx, wy in points_world:
            row, col = self.base.world_to_cell(wx, wy)
            for dr in range(-radius_cells, radius_cells + 1):
                for dc in range(-radius_cells, radius_cells + 1):
                    cell = (row + dr, col + dc)
                    if keep_clear_of is not None:
                        cx, cy = self.base.cell_to_world(*cell)
                        if hypot(cx - keep_clear_of[0], cy - keep_clear_of[1]) < keep_clear_radius:
                            continue
                    self.extra.add(cell)
 
 
class SafetyLayer:
    SECTOR_WIDTH = 0.1745          # 10 degrees
    PATH_MARGIN = 0.03             # emergency strip half-width = robot radius + this
 
    def __init__(
        self,
        emergency_distance,
        emergency_release_distance,
        avoidance_distance,
        emergency_turn_speed,
        minimum_turn_steps,
        clear_steps_required,
        escape_forward_speed,
        escape_forward_steps,
        maximum_recoveries_per_waypoint,
        robot_radius=0.037,
        safety_margin=0.02,
        max_lidar_range=2.5,
        minimum_gap_angle=0.12,
        blocked_scans_required=5,
        gap_turn_gain=1.5,
        maximum_avoidance_speed=0.07,
        attractive_gain=1.0,
        repulsive_gain=0.00013,
        local_minimum_threshold=0.2,
        influence_clearance=0.15,
        wall_influence_clearance=0.08,
    ):
        # Safety distances.
        self.emergency_distance = emergency_distance
        self.emergency_release_distance = emergency_release_distance
        self.avoidance_distance = avoidance_distance
 
        # Turning settings.
        self.emergency_turn_speed = abs(emergency_turn_speed)
        self.gap_turn_gain = gap_turn_gain
 
        # Recovery configuration.
        self.minimum_turn_steps = max(1, int(minimum_turn_steps))
        self.clear_steps_required = max(1, int(clear_steps_required))
        self.escape_forward_speed = max(0.0, escape_forward_speed)
        self.escape_forward_steps = max(0, int(escape_forward_steps))
        self.maximum_recoveries_per_waypoint = max(1, int(maximum_recoveries_per_waypoint))
        self.blocked_scans_required = max(1, int(blocked_scans_required))
 
        # Robot geometry.
        self.robot_radius = max(0.0, robot_radius)
        self.safety_margin = max(0.0, safety_margin)
        self.max_lidar_range = max(0.01, max_lidar_range)
        self.minimum_gap_angle = minimum_gap_angle
        self.maximum_avoidance_speed = max(0.0, maximum_avoidance_speed)
 
        # APF settings.
        self.attractive_gain = max(0.0, attractive_gain)
        self.repulsive_gain = max(0.0, repulsive_gain)
        self.local_minimum_threshold = max(0.0, local_minimum_threshold)
        self.influence_clearance = influence_clearance
        self.wall_influence_clearance = wall_influence_clearance
 
        self.replan_count = 0
        self.reset_for_waypoint()

    @property
    def avoiding(self) -> bool:
        return self.state in ("avoiding", "local_minimum", "escape", "emergency")
 
    def reset_for_waypoint(self) -> None:
        self.blocked = False
        self.replan_requested = False
        self.blocked_scan_count = 0
        self.recovery_count = 0
        self.escape_steps_remaining = 0
        self.turn_direction = 1.0
        self.state = "clear"
        self.replan_count = 0
 
    def after_replan(self) -> None:
        """A new A* route exists: clear the avoidance state, keep the count."""
        count = self.replan_count + 1
        self.reset_for_waypoint()
        self.replan_count = count
 
    def _request_replan(self, minimum_front):
        self.blocked = True
        self.replan_requested = True
        self.state = "blocked"
        return 0.0, 0.0, minimum_front
 
    def _valid_scan_points(self, points):
        valid_points = []
        for point in points:
            if len(point) < 2:
                continue
            x, y = point[0], point[1]
            if not isfinite(x) or not isfinite(y):
                continue
            distance = hypot(x, y)
            if distance <= 0.001 or distance > self.max_lidar_range:
                continue
            valid_points.append((x, y))
        return valid_points
 
    @staticmethod
    def _minimum_front_range(points):
        front_ranges = []
        for x, y in points:
            if x > 0 and abs(atan2(y, x)) < 0.55:
                front_ranges.append(hypot(x, y))
        return min(front_ranges, default=inf)
 
    @staticmethod
    def _strip_range(points, half_width):
        """Closest point inside the strip the robot sweeps when driving straight."""
        best = inf
        for x, y in points:
            if x > 0.0 and abs(y) < half_width and x < best:
                best = x
        return best
 
    def _choose_escape_direction(self, points):
        left_clearance = min((hypot(x, y) for x, y in points if y > 0.02), default=inf)
        right_clearance = min((hypot(x, y) for x, y in points if y < -0.02), default=inf)
        if left_clearance > right_clearance:
            return 1.0
        if right_clearance > left_clearance:
            return -1.0
        return -self.turn_direction
 

    def _repulsive_force(self, points, influence):
        """Repulsion from the closest point in each 10 degree sector ahead."""
        closest = {}
        for x, y in points:
            if x < -0.02:
                continue                      # behind the robot
            distance = hypot(x, y)
            clearance = distance - self.robot_radius
            if clearance >= influence:
                continue
            sector = int((atan2(y, x) + pi) / self.SECTOR_WIDTH)
            if sector not in closest or distance < closest[sector][0]:
                closest[sector] = (distance, x, y)
 
        force_x = force_y = 0.0
        for distance, x, y in closest.values():
            clearance = max(0.01, distance - self.robot_radius)
            # F_rep = k_rep * (1/c - 1/c0) * (1/c^2)
            magnitude = self.repulsive_gain * (
                (1.0 / clearance) - (1.0 / influence)
            ) * (1.0 / (clearance ** 2))
            magnitude = min(magnitude, 2.0)
            force_x -= magnitude * x / distance
            force_y -= magnitude * y / distance
        return force_x, force_y, len(closest)
 
    def _calculate_apf_force(self, unmapped_points, mapped_points, preferred_angle):
        force_x = self.attractive_gain * cos(preferred_angle)
        force_y = self.attractive_gain * sin(preferred_angle)
 
        rep_x, rep_y, active = self._repulsive_force(unmapped_points, self.influence_clearance)
        wall_x, wall_y, wall_active = self._repulsive_force(
            mapped_points, self.wall_influence_clearance
        )
        return force_x + rep_x + wall_x, force_y + rep_y + wall_y, active + wall_active
 
    
    def filter_command(
        self,
        linear_speed,
        angular_speed,
        scan_points_robot,
        unmapped_points=None,
        preferred_angle=0.0,
    ):
        """Return (linear, angular, minimum_front_range_of_ALL_points)."""
        scan_points_robot = self._valid_scan_points(scan_points_robot)
        if unmapped_points is None:
            unmapped_points = scan_points_robot
            mapped_points = []
        else:
            unmapped_points = self._valid_scan_points(unmapped_points)
            unmapped_set = set(unmapped_points)
            mapped_points = [p for p in scan_points_robot if p not in unmapped_set]
 
        minimum_front = self._minimum_front_range(scan_points_robot)
        path_front = self._strip_range(
            scan_points_robot, self.robot_radius + self.PATH_MARGIN
        )
 
        # Keep an existing replan request active until the controller replans.
        if self.replan_requested or self.blocked:
            self.state = "blocked"
            return 0.0, 0.0, minimum_front
 
        # Escape turn in progress (local-minimum recovery).
        if self.escape_steps_remaining > 0:
            self.escape_steps_remaining -= 1
            self.state = "escape"
            return 0.0, self.turn_direction * self.emergency_turn_speed, minimum_front
 
        # The waypoint follower is turning in place: rotation cannot hit
        # anything, so let it finish the turn.
        if linear_speed <= 0.005:
            self.blocked_scan_count = 0
            return 0.0, angular_speed, minimum_front
 
        # Something (wall or blocker) directly in the robot's path: stop.
        if path_front <= self.emergency_distance:
            self.state = "emergency"
            return self._count_local_minimum(scan_points_robot, minimum_front)
 
        force_x, force_y, active = self._calculate_apf_force(
            unmapped_points, mapped_points, preferred_angle
        )
 
        # No obstacle within the influence region: plain waypoint following.
        if active == 0:
            self.blocked_scan_count = 0
            self.state = "clear"
            return linear_speed, angular_speed, minimum_front
 
        # Local minimum: no progress possible along the goal direction.
        progress = force_x * cos(preferred_angle) + force_y * sin(preferred_angle)
        if progress < self.local_minimum_threshold * self.attractive_gain:
            self.state = "local_minimum"
            return self._count_local_minimum(scan_points_robot, minimum_front)
 
        self.blocked_scan_count = 0
 
        # Steer along the net force.
        desired_heading = atan2(force_y, force_x)
        maximum_heading = 1.2
        desired_heading = max(-maximum_heading, min(maximum_heading, desired_heading))
 
        new_angular_speed = self.gap_turn_gain * desired_heading
        new_angular_speed = max(
            -self.emergency_turn_speed, min(self.emergency_turn_speed, new_angular_speed)
        )
        self.turn_direction = 1.0 if new_angular_speed >= 0.0 else -1.0
 
        base_speed = min(max(linear_speed, 0.04), self.maximum_avoidance_speed)
        new_linear_speed = base_speed * max(0.0, cos(desired_heading))
 
        # Slow down as the path ahead closes.
        if path_front < self.avoidance_distance:
            span = max(0.001, self.avoidance_distance - self.emergency_distance)
            new_linear_speed *= max(0.0, min(1.0, (path_front - self.emergency_distance) / span))
 
        self.state = "avoiding"
        return new_linear_speed, new_angular_speed, minimum_front
 
    def _count_local_minimum(self, points, minimum_front):
        """Stop; after a few stuck scans, escape or (if escapes failed) replan."""
        self.blocked_scan_count += 1
        if self.blocked_scan_count < self.blocked_scans_required:
            return 0.0, 0.0, minimum_front
 
        self.blocked_scan_count = 0
        if self.recovery_count < self.maximum_recoveries_per_waypoint:
            self.recovery_count += 1
            self.turn_direction = self._choose_escape_direction(points)
            self.escape_steps_remaining = self.minimum_turn_steps
            self.state = "escape"
            return 0.0, self.turn_direction * self.emergency_turn_speed, minimum_front
 
        return self._request_replan(minimum_front)
 
 
def unicycle_to_wheels(
    linear_speed: float,
    angular_speed: float,
    wheel_radius: float,
    axle_length: float,
    max_wheel_speed: float,
) -> tuple[float, float]:
    left = (linear_speed - 0.5 * axle_length * angular_speed) / wheel_radius
    right = (linear_speed + 0.5 * axle_length * angular_speed) / wheel_radius
    scale = max(1.0, abs(left) / max_wheel_speed, abs(right) / max_wheel_speed)
    return left / scale, right / scale
 