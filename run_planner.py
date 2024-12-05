from pathlib import Path

from commonroad.common.file_reader import CommonRoadFileReader
from commonroad.planning.planning_problem import PlanningProblem
from commonroad_route_planner.reference_path import ReferencePath
from commonroad_route_planner.fast_api.fast_api import generate_reference_path_from_lanelet_network_and_planning_problem

from commonroad_idm_planner.configuration.planner_config import IDMConfig, IDMConfigFactory


# typing
from typing import Union

from commonroad_idm_planner.idm_planner import IDMPlanner
from commonroad_idm_planner.idm_trajectory import IDMTrajectory


def main(
    scenario_path: Union[Path, str],
) -> None:

    scenario, planning_problem_set = CommonRoadFileReader(scenario_path).open()
    planning_problem: PlanningProblem = list(planning_problem_set.planning_problem_dict.values())[0]

    config: IDMConfig = IDMConfigFactory().generate_default_config()

    reference_path: ReferencePath = generate_reference_path_from_lanelet_network_and_planning_problem(
        lanelet_network=scenario.lanelet_network,
        planning_problem=planning_problem
    )

    idm_planner = IDMPlanner(
        scenario=scenario,
        planning_problem=planning_problem,
        config=config,
        reference_path=reference_path
    )

    trajectory: IDMTrajectory = idm_planner.plan()

    x = 3







if __name__ == "__main__":
    scenario_path = "/home/tmasc/projects/cr-idm-planner/commonroad-idm-planner/scenarios/ZAM_Tutorial_Urban-3_2.xml"
    main(scenario_path=scenario_path)






