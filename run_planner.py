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
from commonroad_idm_planner.util.visualization import visualize_idm_trajectory


def main(
    scenario_path: Union[Path, str],
    show_plots: bool = True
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

    if show_plots:
        visualize_idm_trajectory(
            scenario=scenario,
            planning_problem=planning_problem,
            reference_path=reference_path,
            idm_trajectory=trajectory,
            idm_config=config,
        )







if __name__ == "__main__":
    scenario_path = "/home/tmasc/projects/cr-idm-planner/commonroad-idm-planner/scenarios/C-USA_US101-31_1_T-1.xml"
    main(scenario_path=scenario_path)






