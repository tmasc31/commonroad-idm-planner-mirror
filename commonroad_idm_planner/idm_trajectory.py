from dataclasses import dataclass
import warnings

import numpy as np

from typing import Dict, Optional, Union

from commonroad.planning.planning_problem import PlanningProblem


@dataclass
class IDMState:
    position: np.ndarray
    velocity: float
    acceleration: float
    time_step: int
    sanity: bool = False

    def __post_init__(self):
        self.sanity = self.sanity_check()

    def sanity_check(self) -> bool:
        return True if self.time_step >= 0 else False



class IDMTrajectory:
    def __init__(
            self
    ) -> None:
        self._state_dict: Dict[int, IDMState] = {}

    @property
    def initial_state(self) -> Union[IDMState, None]:
        """
        :return:
        """
        return self._state_dict[min(self._state_dict.keys())] if self._state_dict else None

    @property
    def final_state(self) -> Union[IDMState, None]:
        """
        :return:
        """
        return self._state_dict[max(self._state_dict.keys())] if self._state_dict else None

    @property
    def num_time_steps(self) -> int:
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
            time_step=planning_problem.initial_state.time_step
        )
        self._state_dict[idm_state.time_step] = idm_state

    def add_idm_state(
            self,
            idm_state: IDMState
    ) -> None:
        """
        add idm state
        :param idm_state:
        :return:
        """
        if idm_state.time_step in self._state_dict.keys():
            raise KeyError(f"state dict already contains an entry for time step {idm_state.time_step}")
        else:
            self._state_dict[idm_state.time_step] = idm_state
            self._state_dict = dict(sorted(self._state_dict.items()))



