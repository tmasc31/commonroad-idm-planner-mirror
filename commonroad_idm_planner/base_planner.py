from abc import ABC, abstractmethod
import logging

from commonroad.planning.planning_problem import PlanningProblem
from commonroad.scenario.scenario import Scenario
from commonroad_route_planner.reference_path import ReferencePath
from commonroad_dc.pycrcc import CollisionChecker

# own code
from commonroad_idm_planner.configuration.planner_config import IDMConfig
from commonroad_idm_planner.idm_trajectory import IDMTrajectory
from commonroad_idm_planner.util.pp_util import sanity_check_planning_problem


class BasePlanner(ABC):

    def __init__(
            self,
            scenario: Scenario,
            planning_problem: PlanningProblem,
            config: IDMConfig,
            logging_level: int = logging.INFO
    ) -> None:
        logging.basicConfig(level=logging_level)
        self._logger = logging.getLogger("cr_idm.base_planner")
        self._scenario = scenario
        self._planning_problem = planning_problem
        self._config = config

        # collision checker
        self._collision_checker: CollisionChecker = None

        sanity_check_planning_problem(planning_problem=planning_problem)

    @property
    def scenario(self) -> Scenario:
        return self._scenario

    @property
    def planning_problem(self) -> PlanningProblem:
        return self._planning_problem

    @property
    def config(self) -> IDMConfig:
        return self._config

    @property
    def logger(self) -> logging.Logger:
        """
        :return: logger
        """
        return self._logger

    @abstractmethod
    def plan(self) -> IDMTrajectory:
        pass

    @abstractmethod
    def re_plan(
            self,
            planning_problem: PlanningProblem,
            reference_path: ReferencePath
    ) -> IDMTrajectory:
        pass

    @abstractmethod
    def update_config(
            self,
            config: IDMConfig,
    ) -> None:
        pass