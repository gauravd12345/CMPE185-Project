from __future__ import annotations

from dataclasses import dataclass
from math import atan2, cos, exp, floor, hypot, log, pi, sin, sqrt
from random import Random
from statistics import NormalDist

from odometry import Pose2D, wrap_angle


@dataclass
class Particle:
    x: float
    y: float
    theta: float
    weight: float


class LikelihoodField:
    def __init__(self, grid, sigma_hit, z_hit, z_rand, sigma_monitor=0.05, max_distance=0.6, subdivide=4,
                 wall_surface_tolerance=0.16):
        self.resolution = grid.resolution / subdivide
        self.inverse_resolution = 1.0 / self.resolution
        self.origin_x = grid.origin_x
        self.origin_y = grid.origin_y
        self.max_distance = max_distance
        self.width = grid.width * subdivide
        self.height = grid.height * subdivide

        self.coarse_resolution = grid.resolution
        self.coarse_width = grid.width
        self.coarse_height = grid.height
        self.free_cells = [
            (row, col)
            for row in range(grid.height)
            for col in range(grid.width)
            if not grid.occupied(row, col)
        ]
        self.grid = grid

        width, height = self.width, self.height
        occupied = [False] * (width * height)

        # Fine occupancy, stored bottom-up (row 0 = lowest y) like the lookup.
        for row in range(grid.height):
            row_from_bottom = grid.height - 1 - row
            for col in range(grid.width):
                if not grid.occupied(row, col):
                    continue
                for a in range(subdivide):
                    base = (row_from_bottom * subdivide + a) * width + col * subdivide
                    for b in range(subdivide):
                        occupied[base + b] = True

        root2, root5 = 2.0 ** 0.5, 5.0 ** 0.5
        forward = [
            (-1, -1, root2), (-1, 0, 1.0), (-1, 1, root2), (0, -1, 1.0),
            (-2, -1, root5), (-2, 1, root5), (-1, -2, root5), (-1, 2, root5),
        ]
        backward = [(-dr, -dc, w) for dr, dc, w in forward]

        def chamfer(source_is_occupied: bool):
            """Distance (in fine cells) to the nearest occupied / free cell."""
            big = 1e9
            dist = [0.0 if (flag == source_is_occupied) else big for flag in occupied]
            for row in range(height):
                for col in range(width):
                    index = row * width + col
                    best = dist[index]
                    for dr, dc, w in forward:
                        r, c = row + dr, col + dc
                        if 0 <= r < height and 0 <= c < width:
                            candidate = dist[r * width + c] + w
                            if candidate < best:
                                best = candidate
                    dist[index] = best
            for row in range(height - 1, -1, -1):
                for col in range(width - 1, -1, -1):
                    index = row * width + col
                    best = dist[index]
                    for dr, dc, w in backward:
                        r, c = row + dr, col + dc
                        if 0 <= r < height and 0 <= c < width:
                            candidate = dist[r * width + c] + w
                            if candidate < best:
                                best = candidate
                    dist[index] = best
            return dist

        to_wall = chamfer(True)     # for free cells: distance to the nearest wall cell
        to_free = chamfer(False)    # for wall cells: distance to the nearest free cell

        two_sigma_squared = 2.0 * sigma_hit * sigma_hit
        half = 0.5 * self.resolution
        two_sigma_monitor = 2.0 * sigma_monitor * sigma_monitor
        self.sharp = []
        self.hit = []
        self.logp = []
        self.wall = []
        for index, is_wall in enumerate(occupied):
            # Distance to the nearest wall FACE, measured on both sides: free
            # cells count the way to the wall, wall cells count their depth
            # below the surface.  Without the depth term a beam that ends on
            # the far face of a 0.1 m wall looks perfect, which makes rooms
            # that are translated copies of each other indistinguishable.
            value = to_free[index] if is_wall else to_wall[index]
            meters = max(0.0, value * self.resolution - half)
            depth = 0.0
            if is_wall:
                # The map is drawn thicker than the Webots walls: interior
                # walls by 0.05 m per side, and the top (y=3) and right (x=4)
                # outer walls by 0.15 m.  Real LiDAR hits therefore land up to
                # 0.15 m INSIDE a map wall, so that band counts as surface.
                depth = meters + half
                meters = max(0.0, depth - wall_surface_tolerance)
            meters = min(meters, max_distance)
            e = exp(-meters * meters / two_sigma_squared)
            self.hit.append(e)
            self.sharp.append(exp(-meters * meters / two_sigma_monitor))
            self.logp.append(log(z_hit * e + z_rand))
            self.wall.append(is_wall and depth > 0.065)   # inside the real wall body

        self.outside_hit = exp(-max_distance * max_distance / two_sigma_squared)
        self.outside_sharp = exp(-max_distance * max_distance / two_sigma_monitor)
        self.outside_logp = log(z_hit * self.outside_hit + z_rand)


class StudentLocalizer:
    def __init__(
        self,
        initial_pose: tuple[float, float, float],
        particle_count: int = 300,
        *,
        mode: str = "particle_filter",
        initial_position_std: float = 0.10,
        initial_heading_std: float = 0.10,
        global_start: bool = False,
        adaptive: bool = False,
        min_particles: int = 100,
        max_particles: int = 800,
        kld_epsilon: float = 0.05,
        kld_delta: float = 0.01,
        bin_xy: float = 0.20,
        bin_theta: float = 0.35,
        lidar_points: int = 30,
        sigma_hit: float = 0.08,
        z_hit: float = 0.9,
        z_rand: float = 0.1,
        temper: float = 0.30,
        seed: int = 185,
    ) -> None:
        self.initial_pose = initial_pose
        self.particle_count = int(particle_count)
        self.mode = mode
        self.initial_position_std = initial_position_std
        self.initial_heading_std = initial_heading_std
        self.global_start = global_start

        self.adaptive = adaptive
        self.min_particles = int(min_particles)
        self.max_particles = int(max_particles)
        self.kld_epsilon = kld_epsilon
        self.kld_z = NormalDist().inv_cdf(1.0 - kld_delta)
        self.bin_xy = bin_xy
        self.bin_theta = bin_theta

        self.lidar_points = int(lidar_points)
        self.sigma_hit = sigma_hit
        self.z_hit = z_hit
        self.z_rand = z_rand
        self.temper = temper
        self.free_fractions = (0.40, 0.75)
        self.proposal_factor = 8
        self.free_space_penalty = 6.0
        self.free_step = 0.06
        self.relocalize_lidar_points = int(round(1.5 * lidar_points))
        self.exit_rival_ratio = 0.10
        self.minimum_scan_points = 8

        # Motion noise: proportional to the motion plus a small floor.
        self.noise_distance_ratio = 0.10
        self.noise_distance_floor = 0.0003
        self.noise_heading_ratio = 0.06
        self.noise_heading_per_meter = 0.05
        self.noise_heading_floor = 0.0005

        # Kidnapped-robot monitor.
        self.lost_absolute = 0.55       # fast score below this ...
        self.lost_relative = 0.70       # ... and below this fraction of the slow score
        self.lost_steps_required = 8
        self.fast_alpha = 0.30
        self.slow_alpha = 0.01
        self.inject_fraction = 0.10     # random particles per step while relocalizing
        self.exit_hit = 0.80
        self.exit_mass = 0.80          # one mode must hold 80 % of the belief
        self.exit_confirm_steps = 20
        self.relocalize_min_steps = 40
        self.relocalize_timeout_steps = 900

        self.random = Random(seed)
        self.particles: list[Particle] = []
        self.field: LikelihoodField | None = None
        self.grid = None

        self.state = "tracking"
        self.estimate = Pose2D(*initial_pose)
        self.fast_score = None
        self.slow_score = None
        self.lost_counter = 0
        self.exit_counter = 0
        self.relocalize_steps = 0
        self.reset_event = False

        self.effective_sample_size = float(self.particle_count)
        self.quality = 0.0
        self.cluster_mass = 1.0
        self.step_count = 0
        self._last_scan: list = []
        self._scan_fracs: list = []

  
    @classmethod
    def from_config(cls, initial_pose, localization_config: dict) -> "StudentLocalizer":
        cfg = localization_config
        return cls(
            initial_pose,
            cfg.get("particle_count_recommendation", 300),
            mode=cfg.get("mode", "particle_filter"),
            initial_position_std=cfg.get("initial_position_std_m", 0.10),
            initial_heading_std=cfg.get("initial_heading_std_rad", 0.10),
            global_start=cfg.get("global_start", False),
            adaptive=cfg.get("adaptive_particles", False),
            min_particles=cfg.get("min_particles", 100),
            max_particles=cfg.get("max_particles", 800),
            lidar_points=cfg.get("lidar_points", 30),
            seed=cfg.get("seed", 185),
        )

    @property
    def lost(self) -> bool:
        return self.state == "relocalizing"

    def consume_reset_event(self) -> bool:
        event = self.reset_event
        self.reset_event = False
        return event

    @property
    def stats(self) -> dict:
        return {
            "particles": len(self.particles),
            "ess": self.effective_sample_size,
            "quality": self.quality,
            "state": self.state,
        }

    def _ensure_field(self, occupancy_grid) -> None:
        if self.field is None or self.grid is not occupancy_grid:
            self.grid = occupancy_grid
            self.field = LikelihoodField(
                occupancy_grid, self.sigma_hit, self.z_hit, self.z_rand
            )

    def initialize(self, occupancy_grid) -> None:
        self._ensure_field(occupancy_grid)
        self.state = "tracking"
        self.fast_score = self.slow_score = None
        self.lost_counter = self.exit_counter = self.relocalize_steps = 0

        if self.mode != "particle_filter":
            self.particles = []
            return

        count = self.max_particles if self.adaptive else self.particle_count
        if self.global_start:
            self.particles = self._uniform_particles(count)
            self.state = "relocalizing"
            return

        self.particles = []
        while len(self.particles) < count:
            x = self.initial_pose[0] + self.random.gauss(0.0, self.initial_position_std)
            y = self.initial_pose[1] + self.random.gauss(0.0, self.initial_position_std)
            theta = wrap_angle(
                self.initial_pose[2] + self.random.gauss(0.0, self.initial_heading_std)
            )
            row, col = occupancy_grid.world_to_cell(x, y)
            if not occupancy_grid.occupied(row, col):
                self.particles.append(Particle(x, y, theta, 1.0 / count))

    def _uniform_particles(self, count: int) -> list[Particle]:
        grid = self.grid
        cells = self.field.free_cells
        particles = []
        for _ in range(count):
            row, col = cells[self.random.randrange(len(cells))]
            x, y = grid.cell_to_world(row, col)
            x += self.random.uniform(-0.5, 0.5) * grid.resolution
            y += self.random.uniform(-0.5, 0.5) * grid.resolution
            theta = self.random.uniform(-pi, pi)
            particles.append(Particle(x, y, theta, 1.0 / count))
        return particles

    def _informed_particles(self, count: int) -> list[Particle]:
        """Global proposals filtered by the current scan (best-of-K sampling).

        Pure uniform sampling almost never lands within 0.1 m / 0.15 rad of
        the true pose.  Drawing ``proposal_factor`` times more candidates and
        keeping only the best-scoring ones searches the whole map every step
        for about the cost of a few extra filter updates.
        """
        scan = self._last_scan
        if len(scan) < self.minimum_scan_points:
            return self._uniform_particles(count)
        candidates = self._uniform_particles(count * self.proposal_factor)
        dense = self._fractions_for(scan, True)
        scores = self._log_scores(candidates, scan, dense)
        order = sorted(range(len(candidates)), key=scores.__getitem__, reverse=True)
        chosen = [candidates[i] for i in order[:count]]
        for p in chosen:
            p.weight = 1.0 / count
        return chosen

   
    def update(
        self,
        odometry_pose: Pose2D,
        delta_motion: tuple[float, float],
        scan_points_robot: list[tuple[float, float]],
        occupancy_grid,
    ) -> Pose2D:
        self.step_count += 1

        if self.mode != "particle_filter":
            self.estimate = Pose2D(*odometry_pose.as_tuple())
            self.state = "odometry_only"
            return self.estimate

        self._ensure_field(occupancy_grid)
        if not self.particles:
            self.initialize(occupancy_grid)

        self._predict(delta_motion)

        scan = self._subsample(scan_points_robot)
        self._last_scan = scan
        self._scan_fracs = self._fractions_for(scan, self.state == "relocalizing")
        if len(scan) >= self.minimum_scan_points:
            self._measurement_update(scan)
            self.estimate = self._estimate_pose()
            self.quality = self._trimmed_hit(self.estimate, scan)
            self._monitor()
            self._resample_if_needed()

        return Pose2D(self.estimate.x, self.estimate.y, self.estimate.theta)

   
    def _predict(self, delta_motion) -> None:
        delta_distance, delta_heading = delta_motion
        gauss = self.random.gauss
        sigma_d = self.noise_distance_ratio * abs(delta_distance) + self.noise_distance_floor
        sigma_h = (
            self.noise_heading_ratio * abs(delta_heading)
            + self.noise_heading_per_meter * abs(delta_distance)
            + self.noise_heading_floor
        )
        for p in self.particles:
            distance = delta_distance + gauss(0.0, sigma_d)
            heading = delta_heading + gauss(0.0, sigma_h)
            midpoint = p.theta + 0.5 * heading
            p.x += distance * cos(midpoint)
            p.y += distance * sin(midpoint)
            p.theta = wrap_angle(p.theta + heading)

    
    def _fractions_for(self, scan, dense: bool):
        """Fractions of each beam at which we check that the path is free.

        Tracking uses two samples per beam.  While relocalizing we sample every
        ``free_step`` metres, because the walls are only 0.1 to 0.2 m thick and
        a sparse check can step right over a wall that a wrong hypothesis would
        make the beam cross.
        """
        if not dense:
            return [self.free_fractions] * len(scan)
        result = []
        for xr, yr in scan:
            r = hypot(xr, yr)
            count = int((r - 0.12) / self.free_step)
            result.append(
                tuple((0.15 + k * self.free_step) / r for k in range(count))
                if r > 0.3 else ()
            )
        return result

    def _subsample(self, scan_points):
        total = len(scan_points)
        # More beams while relocalizing: look-alike rooms differ in only a few.
        wanted = self.relocalize_lidar_points if self.state == "relocalizing" else self.lidar_points
        if total <= wanted:
            return list(scan_points)
        return [scan_points[int(i * total / wanted)] for i in range(wanted)]

    def _log_scores(self, particles, scan, fracs=None) -> list[float]:
        """Un-tempered log-likelihood of every particle for this scan."""
        field = self.field
        hit_log = field.logp
        wall = field.wall
        inverse = field.inverse_resolution
        ox, oy = field.origin_x, field.origin_y
        width, height = field.width, field.height
        outside = field.outside_logp
        if fracs is None:
            fracs = [self.free_fractions] * len(scan)
        free_penalty = self.free_space_penalty

        totals = []
        for p in particles:
            c, s = cos(p.theta), sin(p.theta)
            px, py = p.x, p.y
            total = 0.0
            for (xr, yr), free_fractions in zip(scan, fracs):
                dx = c * xr - s * yr
                dy = s * xr + c * yr
                wx = px + dx
                wy = py + dy
                if wx > ox and wy > oy:
                    col = int((wx - ox) * inverse)
                    row = int((wy - oy) * inverse)
                    if col < width and row < height:
                        total += hit_log[row * width + col]
                    else:
                        total += outside
                else:
                    total += outside

                # Free-space check: a beam cannot pass through a wall.  The
                # likelihood field alone only asks "does the endpoint touch
                # *some* wall", which cannot tell apart rooms that are
                # translated copies of each other (only their doors differ).
                for fraction in free_fractions:
                    mx = px + fraction * dx
                    my = py + fraction * dy
                    if mx > ox and my > oy:
                        col = int((mx - ox) * inverse)
                        row = int((my - oy) * inverse)
                        if col < width and row < height and wall[row * width + col]:
                            total -= free_penalty
                            break

            # A particle inside a wall cannot be the robot.
            if px > ox and py > oy:
                col = int((px - ox) * inverse)
                row = int((py - oy) * inverse)
                if col < width and row < height and wall[row * width + col]:
                    total -= 12.0
                elif col >= width or row >= height:
                    total -= 12.0
            else:
                total -= 12.0
            totals.append(total)

        return totals

    def _measurement_update(self, scan) -> None:
        totals = self._log_scores(self.particles, scan, self._scan_fracs)

        best_total = max(totals)
        temper = self.temper
        weight_sum = 0.0
        for p, total in zip(self.particles, totals):
            p.weight *= exp(temper * (total - best_total))
            weight_sum += p.weight

        # Zero-weight guard: never divide by 0, NaN or inf.
        if not (weight_sum > 1e-300) or weight_sum != weight_sum or weight_sum == float("inf"):
            uniform = 1.0 / len(self.particles)
            for p in self.particles:
                p.weight = uniform
        else:
            inverse_sum = 1.0 / weight_sum
            for p in self.particles:
                p.weight *= inverse_sum

        squared = sum(p.weight * p.weight for p in self.particles)
        self.effective_sample_size = 1.0 / squared if squared > 0.0 else 1.0

    def _trimmed_hit(self, pose: Pose2D, scan, keep: float = 0.7) -> float:
        """Mean sharp scan-match score (0..1) of the best ``keep`` fraction of beams.

        A beam scores 0 if it would have to pass through a wall.  Ignoring the
        worst beams keeps the score high when the unmapped red blocker hides
        part of the scan, but a kidnap still drops it sharply.
        """
        field = self.field
        sharp = field.sharp
        wall = field.wall
        inverse = field.inverse_resolution
        ox, oy = field.origin_x, field.origin_y
        width, height = field.width, field.height
        c, s = cos(pose.theta), sin(pose.theta)
        values = []
        for (xr, yr), fractions in zip(scan, self._scan_fracs):
            dx = c * xr - s * yr
            dy = s * xr + c * yr
            value = field.outside_sharp
            wx, wy = pose.x + dx, pose.y + dy
            if wx > ox and wy > oy:
                col = int((wx - ox) * inverse)
                row = int((wy - oy) * inverse)
                if col < width and row < height:
                    value = sharp[row * width + col]
            for fraction in fractions:
                mx, my = pose.x + fraction * dx, pose.y + fraction * dy
                if mx > ox and my > oy:
                    col = int((mx - ox) * inverse)
                    row = int((my - oy) * inverse)
                    if col < width and row < height and wall[row * width + col]:
                        value = 0.0
                        break
            values.append(value)
        values.sort(reverse=True)
        top = values[: max(1, int(len(values) * keep))]
        return sum(top) / len(top)

 
    def _estimate_pose(self) -> Pose2D:
        best = max(self.particles, key=lambda p: p.weight)
        sum_w = sum_x = sum_y = sum_sin = sum_cos = 0.0
        for p in self.particles:
            if (
                hypot(p.x - best.x, p.y - best.y) <= 0.5
                and abs(wrap_angle(p.theta - best.theta)) <= 0.8
            ):
                w = p.weight
                sum_w += w
                sum_x += w * p.x
                sum_y += w * p.y
                sum_sin += w * sin(p.theta)
                sum_cos += w * cos(p.theta)
        if sum_w <= 0.0:
            return Pose2D(best.x, best.y, best.theta)
        return Pose2D(sum_x / sum_w, sum_y / sum_w, atan2(sum_sin, sum_cos))

    def _cluster_mass(self, pose: Pose2D) -> float:
        mass = 0.0
        for p in self.particles:
            if (
                hypot(p.x - pose.x, p.y - pose.y) <= 0.35
                and abs(wrap_angle(p.theta - pose.theta)) <= 0.6
            ):
                mass += p.weight
        return mass

    def _rival_ratio(self, pose: Pose2D) -> float:
        """Weight of the best particle OUTSIDE the main cluster / best weight.

        Fresh global proposals are injected every step while relocalizing, so a
        look-alike place that explains the scan equally well shows up here with
        a ratio near 1.  We only finish when no such rival exists.
        """
        best = max(p.weight for p in self.particles)
        rival = 0.0
        for p in self.particles:
            if (
                hypot(p.x - pose.x, p.y - pose.y) > 0.5
                or abs(wrap_angle(p.theta - pose.theta)) > 0.8
            ):
                if p.weight > rival:
                    rival = p.weight
        return rival / best if best > 0.0 else 1.0

    def _monitor(self) -> None:
        h = self.quality
        self.cluster_mass = self._cluster_mass(self.estimate)

        if self.state == "tracking":
            if self.fast_score is None:
                self.fast_score = self.slow_score = h
            self.fast_score += self.fast_alpha * (h - self.fast_score)
            if self.fast_score > self.lost_relative * self.slow_score:
                self.slow_score += self.slow_alpha * (h - self.slow_score)

            lost_now = (
                self.fast_score < self.lost_absolute
                and self.fast_score < self.lost_relative * self.slow_score
            )
            self.lost_counter = self.lost_counter + 1 if lost_now else 0

            if self.lost_counter >= self.lost_steps_required:
                self._begin_relocalization()
            return

        # relocalizing: demand a dominant mode AND a strict (90 % of beams) match
        self.relocalize_steps += 1
        strict = self._trimmed_hit(self.estimate, self._last_scan, keep=0.9)
        confident = (
            self.cluster_mass >= self.exit_mass
            and strict >= self.exit_hit
            and self._rival_ratio(self.estimate) <= self.exit_rival_ratio
        )
        self.exit_counter = self.exit_counter + 1 if confident else 0

        finished = (
            self.relocalize_steps >= self.relocalize_min_steps
            and self.exit_counter >= self.exit_confirm_steps
        )
        timed_out = self.relocalize_steps >= self.relocalize_timeout_steps
        if finished or timed_out:
            self.state = "tracking"
            self.fast_score = self.slow_score = max(h, 0.5)
            self.lost_counter = 0
            self.exit_counter = 0
            self.reset_event = True

    def _begin_relocalization(self) -> None:
        self.state = "relocalizing"
        self.relocalize_steps = 0
        self.exit_counter = 0
        self.lost_counter = 0
        count = self.max_particles if self.adaptive else self.particle_count
        self.particles = self._informed_particles(count)

    def _kld_particle_count(self) -> int:
        """KLD-sampling bound for the number of particles (Fox, 2003)."""
        threshold = 0.1 / max(1, len(self.particles))
        bins = set()
        for p in self.particles:
            if p.weight >= threshold:
                bins.add((
                    floor(p.x / self.bin_xy),
                    floor(p.y / self.bin_xy),
                    floor(p.theta / self.bin_theta),
                ))
        k = len(bins)
        if k < 2:
            return self.min_particles
        a = 2.0 / (9.0 * (k - 1))
        n = (k - 1) / (2.0 * self.kld_epsilon) * (1.0 - a + sqrt(a) * self.kld_z) ** 3
        return int(max(self.min_particles, min(self.max_particles, n)))

    def _resample_if_needed(self) -> None:
        current = len(self.particles)
        relocalizing = self.state == "relocalizing"

        target = current
        if self.adaptive:
            target = self.max_particles if relocalizing else self._kld_particle_count()

        count_changes = self.adaptive and abs(target - current) > 0.15 * current
        low_ess = self.effective_sample_size < 0.5 * current

        if relocalizing or count_changes or low_ess:
            self._systematic_resample(target, inject=relocalizing)

    def _systematic_resample(self, new_count: int, inject: bool) -> None:
        particles = self.particles
        cumulative = []
        total = 0.0
        for p in particles:
            total += p.weight
            cumulative.append(total)

        step = total / new_count
        position = self.random.uniform(0.0, step)
        index = 0
        last = len(particles) - 1
        gauss = self.random.gauss

        if inject:
            jitter_xy, jitter_theta = 0.02, 0.03
        else:
            jitter_xy, jitter_theta = 0.004, 0.005

        uniform_weight = 1.0 / new_count
        resampled = []
        for _ in range(new_count):
            while index < last and position > cumulative[index]:
                index += 1
            chosen = particles[index]
            resampled.append(
                Particle(
                    chosen.x + gauss(0.0, jitter_xy),
                    chosen.y + gauss(0.0, jitter_xy),
                    wrap_angle(chosen.theta + gauss(0.0, jitter_theta)),
                    uniform_weight,
                )
            )
            position += step

        if inject:
            fresh = int(self.inject_fraction * new_count)
            for k, particle in enumerate(self._informed_particles(fresh)):
                particle.weight = uniform_weight
                resampled[-(k + 1)] = particle

        self.particles = resampled