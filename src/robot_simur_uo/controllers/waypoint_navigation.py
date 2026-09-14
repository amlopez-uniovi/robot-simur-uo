"""Navegación por una lista de puntos usando *look-ahead*."""

from .navigation_lookahead import NavigationLookAhead


class WaypointNavigationController(NavigationLookAhead):
    """Recorre una lista de puntos en orden."""

    def __init__(
        self,
        waypoints,
        goal_tolerance=0.15,
        linear_gain=1.0,
        steering_gain=2.0,
        lookahead_distance=0.2,
        cycle_waypoints=True,
    ):
        if not waypoints:
            raise ValueError("La lista de waypoints no puede estar vacía")

        super().__init__(linear_gain, steering_gain, lookahead_distance)
        self.waypoints = list(waypoints)
        self.goal_tolerance = goal_tolerance
        self.cycle_waypoints = cycle_waypoints
        self.current_waypoint_index = 0
        self.route_finished = False

        first_x, first_y = self.waypoints[0]
        self.set_target(first_x, first_y, goal_tolerance)

    def update(self, robot):
        """Avanza de waypoint cuando corresponde y calcula el movimiento."""
        pose = robot.get_pose()

        if self.is_target_reached(pose.x, pose.y):
            self._select_next_waypoint()

        if self.route_finished:
            return 0.0, 0.0

        return self.calculate_control_commands(pose.x, pose.y, pose.theta)

    def _select_next_waypoint(self):
        """Selecciona el siguiente punto de la ruta."""
        self.current_waypoint_index += 1

        if self.current_waypoint_index == len(self.waypoints):
            if self.cycle_waypoints:
                self.current_waypoint_index = 0
            else:
                self.route_finished = True
                return

        x, y = self.waypoints[self.current_waypoint_index]
        self.set_target(x, y, self.goal_tolerance)
