from typing import Union, Tuple
from dataclasses import dataclass

import numpy as np
from scipy.spatial.kdtree import KDTree

from commonroad.planning.planning_problem import PlanningProblem
from commonroad.scenario.obstacle import DynamicObstacle
from commonroad.scenario.scenario import Scenario
from commonroad_route_planner.reference_path import ReferencePath
from shapely.geometry.linestring import LineString

# own code
from commonroad_idm_planner.base_planner import BasePlanner
from commonroad_idm_planner.configuration.planner_config import IDMConfig
from commonroad_idm_planner.idm_trajectory import IDMTrajectory, IDMState


@dataclass
class ClosestObstacleInfo:
    exist: bool
    obstacle_id: int
    time_step: int
    distance: float




def get_closest_obstacle_front_on_reference_path(
        scenario: Scenario,
        reference_path: np.ndarray,
        path_length_per_point: np.ndarray,
        current_position: np.ndarray,
        time_step_start: int,
        time_step_end: int
) -> ClosestObstacleInfo:

    exists: bool = False
    dyn_id: int = None
    distance: float = np.infty
    time_idx: int = np.infty

    if len(scenario.dynamic_obstacles) > 0:
        kdtree = KDTree(reference_path)
        _, idx_current = kdtree.query(current_position)

        front_path: np.ndarray = reference_path[idx_current:, :]
        shapely_polyline: LineString = LineString(front_path)

        # TODO: consider actual distances, shapes
        for obstacle in scenario.dynamic_obstacles:
            for idx in range(time_step_start, min(time_idx, time_step_end, obstacle.prediction.final_time_step) + 1):
                if (
                        obstacle.occupancy_at_time(time_step=idx).shape.shapely_object.intersects(shapely_polyline)
                        and idx < time_idx
                ):
                    time_idx = idx
                    exists = True
                    dyn_id = obstacle.obstacle_id
                    _, idx_new = kdtree.query(obstacle.occupancy_at_time(time_step=idx).shape.center)
                    distance = path_length_per_point[idx_new] - path_length_per_point[idx_current]
                    break

    return ClosestObstacleInfo(
        exist=exists,
        obstacle_id=dyn_id,
        time_step=time_idx,
        distance=distance
    )
