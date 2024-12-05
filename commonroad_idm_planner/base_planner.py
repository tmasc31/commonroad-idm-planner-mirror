from abc import ABC, abstractmethod

from commonroad.planning.planning_problem import PlanningProblem
from commonroad.scenario.scenario import Scenario

# own code
from commonroad_idm_planner.configuration.planner_config import IDMConfig
from commonroad_idm_planner.idm_trajectory import IDMTrajectory


class BasePlanner(ABC):

    def __init__(
            self,
            scenario: Scenario,
            planning_problem: PlanningProblem,
            config: IDMConfig
    ) -> None:
        self._scenario = scenario
        self._planning_problem = planning_problem
        self._config = config

    @property
    def scenario(self) -> Scenario:
        return self._scenario

    @property
    def planning_problem(self) -> PlanningProblem:
        return self._planning_problem

    @property
    def config(self) -> IDMConfig:
        return self._config


    """
    @abstractmethod
    def update_config(
            self,
            config: IDMConfig,
    ) -> None:
        pass

    @abstractmethod
    def update_planning_problem(
            self,
            planning_problem: PlanningProblem,
    ) -> None:
        pass

    @abstractmethod
    def update_scenario(
            self,
            scenario: Scenario,
    ) -> None:
        pass

    @abstractmethod
    def plan(self) -> IDMTrajectory:
        pass
    """