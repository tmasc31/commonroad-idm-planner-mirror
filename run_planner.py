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
from commonroad_idm_planner.util.planning import PlanningProblemFactory
from commonroad_idm_planner.util.visualization.visualize_scenario import visualize_idm_trajectory
from commonroad_idm_planner.util.visualization.visualize_physics import visualize_physics


def main(
    scenario_path: Union[Path, str],
    show_plots: bool = True
) -> None:

    pp_factory: PlanningProblemFactory = PlanningProblemFactory()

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

    trajectory_one_cycle: IDMTrajectory = idm_planner.plan()

    for replan_cycle_idx in range(6):
        new_pp: PlanningProblem = pp_factory.planning_problem_from_idm_state(
            idm_state=trajectory_one_cycle.final_state,
            goal_region=planning_problem.goal,
            planning_problem_id=planning_problem.planning_problem_id + 20000 + replan_cycle_idx
        )

        new_rp: ReferencePath = generate_reference_path_from_lanelet_network_and_planning_problem(
            lanelet_network=scenario.lanelet_network,
            planning_problem=new_pp
        )

        trajectory_one_cycle: IDMTrajectory = idm_planner.re_plan(
            planning_problem=new_pp,
            reference_path=new_rp
        )

        if idm_planner.is_goal_reached == True:
            idm_planner.logger.info(
                f"Goal is reached:  \n"
                f"  {idm_planner.goal_state}"
            )
            break



    if show_plots:
        visualize_idm_trajectory(
            scenario=scenario,
            planning_problem=planning_problem,
            reference_path=reference_path,
            idm_trajectory=idm_planner.trajectory_over_scenario,
            idm_config=config,
        )

        visualize_physics(
            idm_trajectory=idm_planner.trajectory_over_scenario,
            idm_config=config
        )







if __name__ == "__main__":
    scenario_path = "/home/tmasc/projects/cr-idm-planner/commonroad-idm-planner/scenarios/C-USA_US101-31_1_T-1.xml"
    main(scenario_path=scenario_path)






