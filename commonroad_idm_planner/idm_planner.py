import math
from typing import Union, Tuple
import logging

import numpy as np
from commonroad.scenario.state import CustomState
from numpy.core.fromnumeric import argmin
from scipy.spatial.kdtree import KDTree

from commonroad.planning.planning_problem import PlanningProblem
from commonroad.scenario.obstacle import DynamicObstacle
from commonroad.scenario.scenario import Scenario
from commonroad_route_planner.reference_path import ReferencePath
from shapely.geometry.linestring import LineString
import warnings

# own code
from commonroad_idm_planner.base_planner import BasePlanner
from commonroad_idm_planner.configuration.planner_config import IDMConfig
from commonroad_idm_planner.idm_trajectory import IDMTrajectory, IDMState
from commonroad_idm_planner.util.closest_obstacle import get_closest_obstacle_front_on_reference_path, ClosestObstacleInfo
from commonroad_idm_planner.util.planning import sanity_check_planning_problem


class IDMPlanner(BasePlanner):
    """
    Planner with basic Intelligent Driver Model
    """
    def __init__(
            self,
            scenario: Scenario,
            planning_problem: PlanningProblem,
            config: IDMConfig,
            reference_path: ReferencePath,
            logging_level: int = logging.INFO
    ) -> None:
        """
        Planner with basic Intelligent Driver Model
        :param scenario: cr scenario
        :param planning_problem: cr planning problem
        :param config: idm config
        :param reference_path: cr reference path
        """

        super().__init__(
            scenario=scenario,
            planning_problem=planning_problem,
            config=config
        )

        self._logger = logging.getLogger("cr_idm.imd_planner")
        self._logger.setLevel(logging_level)

        self._reference_path: ReferencePath = reference_path
        self._trajectory_one_planning_cycle: IDMTrajectory = IDMTrajectory()
        self._trajectory_one_planning_cycle.add_initial_state_from_planning_problem(
            planning_problem=self._planning_problem
        )

        # saves entire trajectory over multiple replans
        self._trajectory_over_scenario: IDMTrajectory = IDMTrajectory()
        self._trajectory_over_scenario.add_initial_state_from_planning_problem(
            planning_problem=self._planning_problem
        )

        # goal information
        self._is_goal_reached: bool = False
        self._goal_state: IDMState = None

    @property
    def trajectory_over_scenario(self) -> IDMTrajectory:
        """
        :return: trajectory over entire scenario, inlcuding multiple replans
        """
        return self._trajectory_over_scenario

    @property
    def is_goal_reached(self) -> bool:
        """
        :return: True if goal is reached
        """
        return self._is_goal_reached

    @property
    def goal_state(self) -> Union[IDMState, None]:
        """
        :return: first state that reaches the goal, returns None if not reachedd
        """
        return self._goal_state

    def plan(self) -> IDMTrajectory:
        """
        Plans for time horizon specified in config
        :return: cr IDM Trajectory for one planning cycle
        """
        closest_obstacle_info: ClosestObstacleInfo = get_closest_obstacle_front_on_reference_path(
            scenario=self._scenario,
            reference_path=self._reference_path.reference_path,
            path_length_per_point=self._reference_path.path_length_per_point,
            current_position=self._trajectory_one_planning_cycle.current_state.position,
            time_step_start=self._trajectory_one_planning_cycle.current_state.time_step,
            time_step_end=self._trajectory_one_planning_cycle.current_state.time_step + self._config.planning_horizon
        )

        # lane following
        if closest_obstacle_info.exist:
            self._logger.info(f"follow mode to obstacle id={closest_obstacle_info.obstacle_id}")
            for idx in range(self._config.planning_horizon + 1):
                self._compute_follow_mode_for_one_time_step(
                    dyn_obstacle_id=closest_obstacle_info.obstacle_id
                )
        else:
            self._logger.info(f"free road mode")
            for idx in range(self._config.planning_horizon + 1):
                self._compute_free_road_velocity_for_one_time_step()

        # add to visited states
        for time_step, state in self._trajectory_one_planning_cycle.state_dict.items():
            # initial state and last state should be ignored
            if state.time_step == self._trajectory_one_planning_cycle.initial_state.time_step:
                continue
            self._trajectory_over_scenario.add_idm_state(idm_state=state)

        # check if goal has been reached
        self._check_goal_reached()


        return self._trajectory_one_planning_cycle


    def re_plan(
            self,
            planning_problem: PlanningProblem,
            reference_path: ReferencePath
    ) -> IDMTrajectory:
        """
        Re-plans with no planning problem and new reference path
        :param planning_problem: cr planning problem
        :param reference_path: cr reference path
        :return: cr IDM Trajectory for one planning cycle
        """
        self._planning_problem = planning_problem
        sanity_check_planning_problem(planning_problem=planning_problem)

        self._reference_path = reference_path
        self._trajectory_one_planning_cycle = IDMTrajectory()
        self._trajectory_one_planning_cycle.add_initial_state_from_planning_problem(
            planning_problem=self._planning_problem
        )
        self._is_goal_reached = False
        self._goal_state = None

        return self.plan()


    def update_config(
            self,
            config: IDMConfig,
    ) -> None:
        """
        Updated config and resets trajectory
        :param config: idm config
        """
        self._config = config
        self._trajectory_one_planning_cycle = IDMTrajectory()
        self._trajectory_one_planning_cycle.add_initial_state_from_planning_problem(planning_problem=self.planning_problem)
        self._is_goal_reached = False


    def _compute_follow_mode_for_one_time_step(
            self,
            dyn_obstacle_id: int,
            step_length: float = 0.1,
            sampling_time: float = 0.01
    ) -> None:
        """
        Computes obstacle follow mode for one time-step using naive foward euler.
        :param dyn_obstacle_id: cr dynamic obstacle id
        :param step_length: length of time step in seconds
        :param sampling_time: length of sampling time step
        """

        if sampling_time >= step_length:
            raise ValueError(f"sampling time step {sampling_time} is greater then step length {step_length}")

        # kdtree
        kd_tree: KDTree = KDTree(self._reference_path.reference_path)

        # current time step
        current_time_step: int = self._trajectory_one_planning_cycle.current_state.time_step

        # get dynamic obstacle
        dyn_obs: DynamicObstacle = self._scenario.obstacle_by_id(dyn_obstacle_id)
        do_state = dyn_obs.state_at_time(current_time_step)

        if do_state is None:
            self._logger.warning(
                f"Dynamic Obstacle {dyn_obstacle_id} does not have trajectory at step {current_time_step}. "
                f"Computing free road velocity instead"
            )
            self._compute_free_road_velocity_for_one_time_step()

        else:
            do_position: np.ndarray = do_state.position
            _, do_idx = kd_tree.query(do_position)
            relative_orientation = self._reference_path.path_orientation[do_idx] - do_state.orientation
            x_alpha_minus_1: float = self._reference_path.path_length_per_point[do_idx]
            v_alpha_minus_1: float = do_state.velocity * math.cos(relative_orientation)
            l_alpha_minus_1: float = dyn_obs.obstacle_shape.length


            v_alpha: float = self._trajectory_one_planning_cycle.current_state.velocity
            v_0: float = self._config.v_desired
            a: float = self._config.maximum_acceleration
            delta: float = self._config.acceleration_exponent


            x_alpha_current = self._trajectory_one_planning_cycle.current_state.position
            v_alpha_current = self._trajectory_one_planning_cycle.current_state.velocity


            _, idx = kd_tree.query(self._trajectory_one_planning_cycle.current_state.position)
            x_last = self._reference_path.path_length_per_point[idx]
            v_last = self._trajectory_one_planning_cycle.current_state.velocity


            s_alpha = x_alpha_minus_1 - self._reference_path.path_length_per_point[idx] - l_alpha_minus_1

            delta_v_alpha = v_alpha - v_alpha_minus_1
            s_star = (self._config.jam_distance_zero + v_alpha * self._config.safe_time_headway +
                      (v_alpha * delta_v_alpha) / 2*math.sqrt(
                        self._config.maximum_acceleration * self._config.desired_deceleration)
                      )


            x_alpha_dot = v_alpha
            v_alpha_dot = a * (1-(v_alpha/v_0)**delta - (s_star/s_alpha)**2)


            steps = int(step_length / sampling_time)

            for step in range(steps + 1):
                x_alpha_current = x_alpha_dot * sampling_time + x_last
                v_alpha_current = v_alpha_dot * sampling_time + v_last

                x_alpha_dot = v_alpha
                v_alpha_dot = a * (1-(v_alpha/v_0)**delta - (s_star/s_alpha)**2)

                x_last = x_alpha_current
                v_last = v_alpha_current

                s_alpha = x_alpha_minus_1 - self._reference_path.path_length_per_point[idx] - l_alpha_minus_1

                delta_v_alpha = v_alpha - v_alpha_minus_1
                s_star = (self._config.jam_distance_zero + v_alpha * self._config.safe_time_headway +
                          (v_alpha * delta_v_alpha) / 2 * math.sqrt(
                            self._config.maximum_acceleration * self._config.desired_deceleration)
                          )

            # move along refernce path
            arc_idx_new = np.argmin(np.abs(self._reference_path.path_length_per_point - x_alpha_current))

            idm_state = IDMState(
                position=self._reference_path.reference_path[arc_idx_new],
                velocity=v_alpha_current,
                acceleration=v_alpha_dot,
                orientation=self._reference_path.path_orientation[arc_idx_new],
                time_step=self._trajectory_one_planning_cycle.final_state.time_step + 1,
            )

            self._trajectory_one_planning_cycle.add_idm_state(
                idm_state=idm_state
            )


    def _compute_free_road_velocity_for_one_time_step(
            self,
            step_length: float = 0.1,
            sampling_time: float = 0.01
    ) -> None:
        """
        Comptue free road velocity using naive forward euler for one time step
        :param step_length: length of time step in seconds
        :param sampling_time: length of sampling time step
        """

        v_alpha: float = self._trajectory_one_planning_cycle.current_state.velocity
        v_0: float = self._config.v_desired
        a: float = self._config.maximum_acceleration
        delta: float = self._config.acceleration_exponent


        x_alpha_current = self._trajectory_one_planning_cycle.current_state.position
        v_alpha_current = self._trajectory_one_planning_cycle.current_state.velocity

        kd_tree: KDTree = KDTree(self._reference_path.reference_path)
        _, idx = kd_tree.query(self._trajectory_one_planning_cycle.current_state.position)
        x_last = self._reference_path.path_length_per_point[idx]
        v_last = self._trajectory_one_planning_cycle.current_state.velocity

        x_alpha_dot = v_alpha
        v_alpha_dot = a * (1-(v_alpha/v_0)**delta)


        steps = int(step_length / sampling_time)

        for step in range(steps + 1):
            x_alpha_current = x_alpha_dot * sampling_time + x_last
            v_alpha_current = v_alpha_dot * sampling_time + v_last

            x_alpha_dot = v_alpha
            v_alpha_dot = a * (1 - ((v_alpha / v_0) ** delta))

            x_last = x_alpha_current
            v_last = v_alpha_current

        # move along refernce path
        arc_idx_new = np.argmin(np.abs(self._reference_path.path_length_per_point - x_alpha_current))

        idm_state = IDMState(
            position=self._reference_path.reference_path[arc_idx_new],
            velocity=v_alpha_current,
            acceleration=v_alpha_dot,
            orientation=self._reference_path.path_orientation[arc_idx_new],
            time_step=self._trajectory_one_planning_cycle.final_state.time_step + 1,
        )

        self._trajectory_one_planning_cycle.add_idm_state(
            idm_state=idm_state
        )


    def _check_goal_reached(self) -> None:
        """
        Checks if goal is reached
        """
        for time_step, state in self._trajectory_one_planning_cycle.state_dict.items():
            if self._planning_problem.goal.is_reached(state.to_cr_custom_state()):
                self._is_goal_reached = True
                self._goal_state = state
                break



