"""Runnable CMPE 185 controller: particle localization, A* planning,
map-aware Bug-style avoidance, and replanning on a temporary obstacle map."""
 
from __future__ import annotations
 
import csv
import json
import math
import time
from pathlib import Path
 
from controller import Robot
 
from coordinate_frames import lidar_point_to_robot_xy
from localization import StudentLocalizer
from navigation import (
    OverlayGrid,
    SafetyLayer,
    WaypointFollower,
    robot_points_to_world,
    split_scan,
    unicycle_to_wheels,
)
from occupancy_grid import OccupancyGrid
from odometry import DifferentialDriveOdometry
from planning import astar, simplify_world_path
from visualization import DisplayVisualizer
 
 
PROJECT_ROOT = Path(__file__).resolve().parents[2]
 
# The map is 0.1 m/cell, so any inflation radius below 0.1 m does nothing.
# 0.15 m dilates every wall by one cell (incl. diagonals).
PLANNING_INFLATION_M = 0.15
 
# Unmapped LiDAR points closer than this are remembered as blocker candidates.
OBSTACLE_MEMORY_RANGE_M = 0.6
OBSTACLE_MEMORY_STEPS = 300        # ~19 s at a 64 ms step
REPLAN_RETRY_STEPS = 80            # if no route exists, wait, then drop the overlay
 
# Kidnapped-robot behaviour: while the localizer is rebuilding its belief the
# pose estimate is meaningless, so the robot does not follow the route.
LOST_SPIN_STEPS = 47               # ~3 s turning in place to collect a full scan
LOST_SPIN_RATE_RAD_S = 0.5
LOST_CREEP_SPEED_M_S = 0.05        # then creep, treating EVERY LiDAR point as an obstacle
 
 
def load_json(path: Path) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))
 
 
def lidar_points_in_robot_frame(lidar) -> list[tuple[float, float]]:
    converted = []
    for point in lidar.getPointCloud():
        planar_point = lidar_point_to_robot_xy(point.x, point.y, point.z)
        if planar_point is not None:
            converted.append(planar_point)
    return converted
 
 
def nearest_free_cell(planning_grid, cell, max_radius_cells=4):
    """If the robot sits inside the inflated margin, start A* from the closest free cell."""
    if not planning_grid.occupied(*cell):
        return cell
    best, best_distance = None, float("inf")
    for dr in range(-max_radius_cells, max_radius_cells + 1):
        for dc in range(-max_radius_cells, max_radius_cells + 1):
            candidate = (cell[0] + dr, cell[1] + dc)
            if planning_grid.occupied(*candidate):
                continue
            distance = math.hypot(dr, dc)
            if distance < best_distance:
                best, best_distance = candidate, distance
    return best if best is not None else cell
 
 
def plan_to_goal(pose, goal, planning_grid):
    if isinstance(pose, tuple):
        x, y = pose[0], pose[1]
    else:
        x, y = pose.x, pose.y
 
    start_cell = nearest_free_cell(planning_grid, planning_grid.world_to_cell(x, y))
    goal_cell = planning_grid.world_to_cell(goal[0], goal[1])
 
    cell_path = astar(planning_grid, start_cell, goal_cell)
    if not cell_path:
        return []
 
    world_path = [planning_grid.cell_to_world(row, col) for row, col in cell_path]
    return simplify_world_path(world_path)
 
 
def main() -> None:
    config = load_json(PROJECT_ROOT / "config" / "project_config.json")
    waypoints_data = load_json(PROJECT_ROOT / "maps" / "waypoints.json")
    grid = OccupancyGrid.from_files(PROJECT_ROOT / "maps" / "building_map.yaml")
 
    robot = Robot()
    time_step = int(robot.getBasicTimeStep())
 
    left_motor = robot.getDevice("left wheel motor")
    right_motor = robot.getDevice("right wheel motor")
    left_encoder = robot.getDevice("left wheel sensor")
    right_encoder = robot.getDevice("right wheel sensor")
    lidar = robot.getDevice("lidar")
    display = robot.getDevice("student display")
    emitter = robot.getDevice("emitter")
 
    left_motor.setPosition(float("inf"))
    right_motor.setPosition(float("inf"))
    left_motor.setVelocity(0.0)
    right_motor.setVelocity(0.0)
 
    motor_acceleration = float(config["robot"].get("motor_acceleration_rad_s2", -1.0))
    if motor_acceleration > 0.0:
        left_motor.setAcceleration(motor_acceleration)
        right_motor.setAcceleration(motor_acceleration)
 
    left_encoder.enable(time_step)
    right_encoder.enable(time_step)
    lidar.enable(time_step)
    lidar.enablePointCloud()
 
    robot_config = config["robot"]
    controller_config = config["controller"]
    initial_pose = tuple(config["coordinate_frame"]["initial_pose"])
 
    odometry = DifferentialDriveOdometry(
        robot_config["wheel_radius_m"],
        robot_config["effective_track_width_m"],
        initial_pose,
    )
 
    localizer = StudentLocalizer.from_config(initial_pose, config["localization"])
    localizer.initialize(grid)
 
    stats_writer = None
    stats_handle = None
    if config["localization"].get("log_stats", True):
        try:
            stats_path = PROJECT_ROOT / "results" / time.strftime("loc_stats_%Y%m%d_%H%M%S.csv")
            stats_handle = stats_path.open("w", newline="", encoding="utf-8")
            stats_writer = csv.writer(stats_handle)
            stats_writer.writerow(
                ["time_s", "particles", "ess", "quality", "state", "update_ms"]
            )
        except OSError:
            stats_writer = None
 
    follower = WaypointFollower(
        robot_config["cruise_speed_m_s"],
        controller_config["waypoint_slowdown_distance_m"],
        controller_config["minimum_drive_speed_m_s"],
        controller_config["rotate_enter_heading_error_rad"],
        controller_config["rotate_exit_heading_error_rad"],
        controller_config["heading_gain"],
        controller_config["maximum_angular_speed_rad_s"],
    )
 
    safety = SafetyLayer(
        controller_config["emergency_stop_distance_m"],
        controller_config["emergency_release_distance_m"],
        controller_config["avoidance_distance_m"],
        controller_config["emergency_turn_speed_rad_s"],
        controller_config["emergency_minimum_turn_steps"],
        controller_config["emergency_clear_steps"],
        controller_config["escape_forward_speed_m_s"],
        controller_config["escape_forward_steps"],
        controller_config["maximum_recoveries_per_waypoint"],
    )
 
    visualizer = DisplayVisualizer(display, grid)
 
    # Static inflated map + temporary overlay for detected blockers.
    planning_grid = OverlayGrid(grid.inflated(PLANNING_INFLATION_M))
 
    goals = list(waypoints_data["delivery_goals"])
    goals.append({"name": "HOME", "position": waypoints_data["home"]["position"]})
 
    mission_goal_index = 0
    mission_complete = False
    active_waypoint = 0
    step_count = 0
    replan_failed_steps = 0
    obstacle_memory: dict[tuple[int, int], tuple[float, float, int]] = {}
    previous_safety_state = "clear"
    lost_steps = 0
    no_route_steps = 0
 
    current_goal = tuple(goals[mission_goal_index]["position"])
    route = plan_to_goal(initial_pose, current_goal, planning_grid)
 
    if not route:
        print("Unable to find an initial path.")
        return
 
    print("CMPE 185 autonomous indoor delivery controller")
    print("Using particle localization, A* planning, and Bug-style avoidance")
 
    while robot.step(time_step) != -1:
        step_count += 1
 
        left_encoder_value = left_encoder.getValue()
        right_encoder_value = right_encoder.getValue()
 
        odometry_pose, delta_motion = odometry.update(
            left_encoder_value,
            right_encoder_value,
        )
 
        scan_points = lidar_points_in_robot_frame(lidar)
 
        update_started = time.perf_counter()
        estimate = localizer.update(odometry_pose, delta_motion, scan_points, grid)
        update_ms = (time.perf_counter() - update_started) * 1000.0
 
        if stats_writer is not None:
            loc_stats = localizer.stats
            stats_writer.writerow([
                f"{robot.getTime():.3f}",
                loc_stats["particles"],
                f"{loc_stats['ess']:.1f}",
                f"{loc_stats['quality']:.3f}",
                loc_stats["state"],
                f"{update_ms:.2f}",
            ])
            if step_count % 50 == 0:
                stats_handle.flush()
 
        localization_lost = localizer.lost
 
        # Belief just recovered after a kidnap (or a timeout): the old route
        # and any avoidance state were built on a wrong pose, so start over.
        if localizer.consume_reset_event():
            print(f"[t={robot.getTime():.1f}s] localization recovered at "
                  f"({estimate.x:.2f}, {estimate.y:.2f}); replanning")
            safety.reset_for_waypoint()
            planning_grid.clear()
            obstacle_memory.clear()
            replan_failed_steps = 0
            active_waypoint = 0
            lost_steps = 0
            if not mission_complete and mission_goal_index < len(goals):
                current_goal = tuple(goals[mission_goal_index]["position"])
                route = plan_to_goal(estimate, current_goal, planning_grid)
 
        # Classify LiDAR points against the STATIC map (known walls vs blocker).
        _, unmapped_points = split_scan(scan_points, estimate, grid)
 
        # Remember nearby unmapped points as blocker candidates for replanning.
        near_unmapped = [
            p for p in unmapped_points
            if math.hypot(p[0], p[1]) < OBSTACLE_MEMORY_RANGE_M
        ]
        for wx, wy in robot_points_to_world(near_unmapped, estimate):
            obstacle_memory[grid.world_to_cell(wx, wy)] = (wx, wy, step_count)
 
        goal_reached = False
 
        if mission_goal_index < len(goals) and not localization_lost:
            current_goal = tuple(goals[mission_goal_index]["position"])
            goal_distance = follower.distance_to(estimate, current_goal)
            if goal_distance <= config["evaluation"]["position_goal_tolerance_m"]:
                goal_reached = True
 
        if goal_reached:
            mission_goal_index += 1
            active_waypoint = 0
            replan_failed_steps = 0
            safety.reset_for_waypoint()
            planning_grid.clear()          # blocker may have moved by now
            obstacle_memory.clear()
 
            if mission_goal_index >= len(goals):
                mission_complete = True
                route = []
            else:
                current_goal = tuple(goals[mission_goal_index]["position"])
                route = plan_to_goal(estimate, current_goal, planning_grid)
                if not route:
                    safety.blocked = True
                    safety.state = "blocked"
 
        if localization_lost and not mission_complete:
            # Belief is being rebuilt.  Turn in place first, then creep and
            # avoid every LiDAR point (mapped or not: the map is not trustworthy
            # until we know where we are) so the scans change enough to
            # separate look-alike rooms.
            lost_steps += 1
            if safety.blocked:
                safety.reset_for_waypoint()      # never stay latched in "blocked" while lost
            if lost_steps <= LOST_SPIN_STEPS:
                linear_speed, angular_speed = 0.0, LOST_SPIN_RATE_RAD_S
                minimum_front = min((math.hypot(x, y) for x, y in scan_points), default=float("inf"))
                controller_state = "relocalizing"
                safety.state = "lost"
            else:
                linear_speed, angular_speed, minimum_front = safety.filter_command(
                    LOST_CREEP_SPEED_M_S, 0.0, scan_points, scan_points,
                )
                controller_state = "relocalizing"
            active_waypoint = 0
 
        elif mission_complete:
            linear_speed = 0.0
            angular_speed = 0.0
            minimum_front = min((math.hypot(x, y) for x, y in scan_points), default=float("inf"))
            controller_state = "complete"
            safety.state = "inactive"
 
        elif not route:
            linear_speed = 0.0
            angular_speed = 0.0
            minimum_front = min((math.hypot(x, y) for x, y in scan_points), default=float("inf"))
            controller_state = "blocked"
            safety.state = "blocked"
 
            # Try again now and then: the pose or the blocker may have changed.
            no_route_steps += 1
            if no_route_steps % 25 == 0 and mission_goal_index < len(goals):
                retry = plan_to_goal(estimate, current_goal, planning_grid)
                if retry:
                    route = retry
                    active_waypoint = 0
                    safety.reset_for_waypoint()
 
        else:
            while (
                active_waypoint < len(route)
                and follower.distance_to(estimate, route[active_waypoint])
                <= controller_config["waypoint_tolerance_m"]
            ):
                active_waypoint += 1
 
            if active_waypoint >= len(route):
                linear_speed = 0.0
                angular_speed = 0.0
                minimum_front = min((math.hypot(x, y) for x, y in scan_points), default=float("inf"))
                controller_state = "waiting_for_replan"
            else:
                linear_speed, angular_speed = follower.command(
                    estimate,
                    route[active_waypoint],
                )
 
                linear_speed, angular_speed, minimum_front = safety.filter_command(
                    linear_speed,
                    angular_speed,
                    scan_points,
                    unmapped_points,
                    preferred_angle=follower.last_heading_error,
                )
 
                controller_state = "avoid" if safety.avoiding else follower.state
 
                if safety.replan_requested:
                    # Put the detected blocker into the temporary planning map.
                    if replan_failed_steps % 10 == 0:
                        recent = [
                            (wx, wy)
                            for wx, wy, stamp in obstacle_memory.values()
                            if step_count - stamp <= OBSTACLE_MEMORY_STEPS
                        ]
                        # Pad the blocker by one cell so the new route keeps
                        # real clearance; if that closes every gap (e.g. the
                        # narrow lanes beside the centre blocker), fall back
                        # to the unpadded blocker.
                        before = set(planning_grid.extra)
                        planning_grid.add_world_points(
                            recent,
                            radius_cells=1,
                            keep_clear_of=(estimate.x, estimate.y),
                        )
                        new_route = plan_to_goal(estimate, current_goal, planning_grid)
                        if not new_route:
                            planning_grid.extra = before
                            planning_grid.add_world_points(
                                recent,
                                keep_clear_of=(estimate.x, estimate.y),
                            )
                            new_route = plan_to_goal(estimate, current_goal, planning_grid)
                    else:
                        new_route = []
 
                    if new_route:
                        route = new_route
                        active_waypoint = 0
                        replan_failed_steps = 0
                        obstacle_memory.clear()
                        safety.after_replan()
                        print(
                            f"[t={robot.getTime():.1f}s] replanned around blocker "
                            f"(replan #{safety.replan_count}, {len(route)} waypoints)"
                        )
                    else:
                        replan_failed_steps += 1
                        linear_speed = 0.0
                        angular_speed = 0.0
                        safety.state = "blocked"
                        controller_state = "blocked"
 
                        if replan_failed_steps >= REPLAN_RETRY_STEPS:
                            # No route with the overlay: the blocker may have moved.
                            planning_grid.clear()
                            obstacle_memory.clear()
                            replan_failed_steps = 0
                            retry_route = plan_to_goal(estimate, current_goal, planning_grid)
                            if retry_route:
                                route = retry_route
                                active_waypoint = 0
                            safety.after_replan()
 
        # Log avoidance phase changes only (no per-step printing).
        if safety.state != previous_safety_state and safety.state in (
            "turning", "following", "blocked", "clear"
        ):
            if "clear" in (safety.state, previous_safety_state) or safety.state == "blocked":
                print(f"[t={robot.getTime():.1f}s] safety: {previous_safety_state} -> {safety.state}")
        previous_safety_state = safety.state
 
        left_speed, right_speed = unicycle_to_wheels(
            linear_speed,
            angular_speed,
            robot_config["wheel_radius_m"],
            robot_config["effective_track_width_m"],
            robot_config["max_wheel_speed_rad_s"],
        )
 
        left_motor.setVelocity(left_speed)
        right_motor.setVelocity(right_speed)
 
        if step_count % controller_config["display_update_steps"] == 0:
            visualizer.draw(
                estimate,
                scan_points,
                route,
                goals,
                min(active_waypoint, max(0, len(route) - 1)),
                config["localization"]["mode"],
                controller_state,
                safety.state,
            )
 
        if step_count % controller_config["telemetry_period_steps"] == 0:
            telemetry = {
                "time": robot.getTime(),
                "estimate": list(estimate.as_tuple()),
                "active_waypoint": active_waypoint,
                "mission_goal_index": mission_goal_index,
                "minimum_lidar_range": (
                    minimum_front if math.isfinite(minimum_front) else None
                ),
                "mission_complete": mission_complete,
                "mode": config["localization"]["mode"],
                "commanded_linear_speed": linear_speed,
                "commanded_angular_speed": angular_speed,
                "left_wheel_speed": left_speed,
                "right_wheel_speed": right_speed,
                "left_encoder_rad": left_encoder_value,
                "right_encoder_rad": right_encoder_value,
                "lidar_point_count": len(scan_points),
                "controller_state": controller_state,
                "safety_state": safety.state,
                "escape_turn_direction": safety.turn_direction,
                "distance_to_waypoint": follower.last_distance,
                "heading_error_to_waypoint": follower.last_heading_error,
                "particle_count": len(localizer.particles),
                "localization_state": localizer.state,
                "localization_quality": localizer.quality,
            }
            emitter.send(json.dumps(telemetry).encode("utf-8"))
 
    if stats_handle is not None:
        stats_handle.close()
 
 
if __name__ == "__main__":
    main()
 