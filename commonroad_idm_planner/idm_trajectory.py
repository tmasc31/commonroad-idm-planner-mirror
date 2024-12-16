from dataclasses import dataclass
import warnings

import numpy as np

from typing import Dict, Optional, Union, List, Tuple

from commonroad.planning.planning_problem import PlanningProblem
from commonroad.scenario.obstacle import DynamicObstacle, ObstacleType
from commonroad.scenario.scenario import Scenario
from commonroad.scenario.state import CustomState, InitialState
from commonroad.scenario.trajectory import Trajectory
from commonroad.scenario.obstacle import TrajectoryPrediction
from commonroad.geometry.shape import Rectangle
from commonroad_dc.pycrcc import CollisionChecker, TimeVariantCollisionObject, RectOBB

from commonroad_idm_planner.util.collision.collision_checks import colliding_obstacles_id_at_step
from commonroad_idm_planner.util.collision.collision_status import CollisionStatus


@dataclass
class IDMState:
    """
    IDM State
    :param position: (2,) np.ndarray cartesian position
    :param acceleration: acceleration
    :param orientation: orientation
    :param time_step: time step
    :param sanity: sanity
    """
    position: np.ndarray
    velocity: float
    acceleration: float
    orientation: float
    time_step: int
    sanity: bool = False

    def __post_init__(self):
        self.sanity = self.sanity_check()

    def sanity_check(self) -> bool:
        return True if self.time_step >= 0 else False

    def to_cr_custom_state(self) -> CustomState:
        """
        Convert to CR custom state
        :return: cr custom state
        """
        return CustomState(
            position=self.position,
            velocity=self.velocity,
            acceleration=self.acceleration,
            orientation=self.orientation,
            yaw_rate=0,
            slip_angle=0,
            time_step=self.time_step
        )

    def to_cr_initial_state(self) -> InitialState:
        """
        convert to cr initial state
        :return: cr initial state
        """
        return InitialState(
            position=self.position,
            velocity=self.velocity,
            acceleration=self.acceleration,
            orientation=self.orientation,
            yaw_rate=0,
            slip_angle=0,
            time_step=self.time_step
        )

    def __str__(self):
        return (
            f"Goal State: \n "
            f"  time_step={self.time_step} \n"
            f"  position={self.position} \n"
            f"  velocity={self.velocity} \n"
            f"  acceleration={self.acceleration} \n"
            )



class IDMTrajectory:
    """
    IDM Trajectory
    """
    def __init__(self) -> None:
        """
        IDM Trajectory
        """
        self._state_dict: Dict[int, IDMState] = {}

    @property
    def initial_state(self) -> Union[IDMState, None]:
        """
        :return: initial state of idm trajectory
        """
        return self._state_dict[min(self._state_dict.keys())] if self._state_dict else None

    @property
    def final_state(self) -> Union[IDMState, None]:
        """
        :return: final state of idm trajectory
        """
        return self._state_dict[max(self._state_dict.keys())] if self._state_dict else None

    @property
    def num_time_steps(self) -> int:
        """
        :return: number of time steps in idm trajectory
        """
        return len(self._state_dict.keys())

    @property
    def final_position(self) -> np.ndarray:
        return self.final_state.position

    @property
    def initial_position(self) -> np.ndarray:
        return self.initial_state.position

    @property
    def state_dict(self) -> Dict[int, IDMState]:
        return self._state_dict

    @property
    def current_state(self) -> Union[IDMState, None]:
        return self._state_dict[max(self._state_dict.keys())] if self._state_dict else None

    @property
    def steps(self) -> Union[List[int], None]:
        return self._state_dict.keys() if self._state_dict else None

    def add_initial_state_from_planning_problem(
            self,
            planning_problem: PlanningProblem
    ) -> None:
        """
        Adds initial state to trajectory from planning problem
        :param planning_problem: cr planning problem
        """
        idm_state = IDMState(
            position=planning_problem.initial_state.position,
            velocity=planning_problem.initial_state.velocity,
            acceleration=planning_problem.initial_state.acceleration,
            orientation=planning_problem.initial_state.orientation,
            time_step=planning_problem.initial_state.time_step
        )
        self._state_dict[idm_state.time_step] = idm_state

    def add_idm_state(
            self,
            idm_state: IDMState
    ) -> None:
        """
        add idm state
        :param idm_state: idm state
        """
        if idm_state.time_step in self._state_dict.keys():
            raise KeyError(f"state dict already contains an entry for time step {idm_state.time_step}")
        else:
            self._state_dict[idm_state.time_step] = idm_state
            self._state_dict = dict(sorted(self._state_dict.items()))


    def remove_idm_state(
            self,
            idm_state: IDMState
    ) -> None:
        """
        Remove an idm state
        :param idm_state: idm state
        """
        if idm_state.time_step not in self._state_dict.keys():
            warnings.warn(f"time step {idm_state.time_step} not in trajectory")
        else:
            self._state_dict.pop(idm_state.time_step)
            self._state_dict = dict(sorted(self._state_dict.items()))

    def remove_all_states_later_than_state(
            self,
            idm_state: IDMState
    ) -> None:
        """
        Remove all states later than given state
        :param idm_state: last state that should be kept
        """
        states = [s for t, s in self._state_dict.items() if t > idm_state.time_step]
        for state in states:
            self.remove_idm_state(state)

    def to_cr_dynamic_obstacle(
            self,
            vehicle_width: float,
            vehicle_length: float,
            vehicle_id: int
    ) -> DynamicObstacle:
        """
        Converts trajectory cr dynamic obstacle for plotting
        :param vehicle_width: vehicle width
        :param vehicle_length: vehicle length
        :param vehicle_id: vehicle id
        :return: cr dynamic obstacle
        """

        if not self._state_dict:
            raise ValueError(f"State dict is empty")

        else:
            # convert to CR obstacle
            initial_state: InitialState = self.initial_state.to_cr_initial_state()
            state_list: List[CustomState] = [state.to_cr_custom_state() for state in self._state_dict.values()]

            cr_trajectory = Trajectory(state_list[0].time_step, state_list)
            shape = Rectangle(width=vehicle_width, length=vehicle_length)

            trajectory_prediction = TrajectoryPrediction(
                trajectory=cr_trajectory,
                shape=shape
            )
            # obstacle generation
            return DynamicObstacle(
                obstacle_id=30000 + vehicle_id,
                obstacle_type=ObstacleType.CAR,
                obstacle_shape=shape,
                initial_state=initial_state,
                prediction=trajectory_prediction,
            )


    def check_collision(
            self,
            collision_checker: CollisionChecker,
            scenario: Scenario,
            vehicle_width: float,
            vehicle_length: float
    ) -> CollisionStatus:
        """
        Checks collision and returns true if so
        :param collision_checker: cr collision checker
        :param vehicle_width: vehicle width
        :param vehicle_length: vehicle length
        :return: true if collision and time step
        """
        half_length: float = vehicle_length / 2
        half_width: float = vehicle_width / 2
        collide_flag: bool = False
        collision_step: int = None
        colliding_obstacles: List[int] = None
        ego_orientation: float = None
        ego_position: float = None

        for step, state in self._state_dict.items():
            # check each pose for collisions
            ego = TimeVariantCollisionObject(state.time_step)
            occupancy = RectOBB(
                half_length,
                half_width,
                state.orientation,
                state.position[0],
                state.position[1]
            )
            ego.append_obstacle(occupancy)
            if collision_checker.collide(ego):
                collide_flag = True
                collision_step = step
                ego_orientation: float = state.orientation
                ego_position: float = state.position
                break
            else:
                pass

        if collide_flag:
            colliding_obstacles = colliding_obstacles_id_at_step(
                scenario=scenario,
                step=collision_step,
                ego_position=ego_position,
                ego_orientation=ego_orientation,
                ego_width=vehicle_width,
                ego_length=vehicle_length
            )


        return CollisionStatus(
            collision_detected=collide_flag,
            time_step=collision_step,
            obstacle_ids=colliding_obstacles
        )







