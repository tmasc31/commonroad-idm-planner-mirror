import os.path
from pathlib import Path

from commonroad.common.file_reader import CommonRoadFileReader
from commonroad.planning.planning_problem import PlanningProblem
from commonroad_route_planner.reference_path import ReferencePath
from commonroad_route_planner.fast_api.fast_api import generate_reference_path_from_lanelet_network_and_planning_problem

from commonroad_idm_planner.configuration.planner_config import IDMConfig, IDMConfigFactory


# typing
from typing import Union, List

from commonroad_idm_planner.idm_path import IDMPath, IDMPathFactory
from commonroad_idm_planner.idm_planner import IDMPlanner
from commonroad_idm_planner.idm_trajectory import IDMTrajectory
from commonroad_idm_planner.scenario_verification.scenario_verifier import ScenarioVerifier, ScenarioProblems
from commonroad_idm_planner.util.collision.collision_status import CollisionStatus
from commonroad_idm_planner.util.pp_util import PlanningProblemFactory
from commonroad_idm_planner.util.visualization.visualize_scenario import visualize_idm_trajectory, make_gif


def main(
    filenames: List[Union[Path, str]],
    dir_path: Union[str, Path],
    save_dir: Union[str, Path],
    replanning_threshold: int = 20,
    save_img: bool = True,
    save_report: bool = True
) -> None:

    if save_report:
        summary_file = os.path.join(save_dir, "summary.txt")
        with open(summary_file, "w") as f:
            f.writelines(["Start Evaluation \n\n"])

    fail_cnt: int = 0

    scenario_verifier = ScenarioVerifier()

    for file_name in filenames:
        print(f'Planning scenario {file_name}')

        scenario_path = os.path.join(dir_path, file_name)

        collision_flag: bool = False
        cnt: int = 0

        pp_factory: PlanningProblemFactory = PlanningProblemFactory()

        scenario, planning_problem_set = CommonRoadFileReader(scenario_path).open()
        planning_problem: PlanningProblem = list(planning_problem_set.planning_problem_dict.values())[0]

        scenario_problems: ScenarioProblems = scenario_verifier.check_scenario_and_planning_problem(
            scenario=scenario,
            planning_problem=planning_problem
        )

        if not scenario_problems.no_problems:
            print(f"{scenario_problems}")



        config: IDMConfig = IDMConfigFactory().generate_default_config()

        reference_path: ReferencePath = generate_reference_path_from_lanelet_network_and_planning_problem(
            lanelet_network=scenario.lanelet_network,
            planning_problem=planning_problem
        )

        idm_path: IDMPath = IDMPathFactory().generate_idm_path_from_cr_route_planner_reference_path(
            cr_reference_path=reference_path
        )

        idm_planner = IDMPlanner(
            scenario=scenario,
            planning_problem=planning_problem,
            config=config,
            idm_path=idm_path
        )

        trajectory_one_cycle: IDMTrajectory = idm_planner.plan()

        collision_status: CollisionStatus = idm_planner.check_collision()
        if collision_status.collision_detected:
            idm_planner.logger.info(f"{collision_status}")
            idm_planner.prune_scenario_trajectory()
            collision_flag = True


        while not idm_planner.is_goal_reached and cnt < replanning_threshold and not collision_flag:
            new_pp: PlanningProblem = pp_factory.planning_problem_from_idm_state(
                idm_state=trajectory_one_cycle.final_state,
                goal_region=planning_problem.goal,
                planning_problem_id=planning_problem.planning_problem_id + 20000 + cnt
            )

            new_rp: ReferencePath = generate_reference_path_from_lanelet_network_and_planning_problem(
                lanelet_network=scenario.lanelet_network,
                planning_problem=new_pp
            )

            new_idm_path: IDMPath = IDMPathFactory().generate_idm_path_from_cr_route_planner_reference_path(
                cr_reference_path=new_rp
            )

            trajectory_one_cycle: IDMTrajectory = idm_planner.re_plan(
                planning_problem=new_pp,
                idm_path=new_idm_path
            )

            collision_status: CollisionStatus = idm_planner.check_collision()

            if collision_status.collision_detected:
                idm_planner.logger.info(f"{collision_status}")
                idm_planner.prune_scenario_trajectory()
                collision_flag = True
                break

            if idm_planner.is_goal_reached:
                idm_planner.logger.info(
                    f"Goal is reached:  \n"
                    f"  planner goal state: {idm_planner.goal_state} \n"
                )
                # prune scenario trajectory so last state is goal state
                idm_planner.prune_scenario_trajectory()
                break

            cnt += 1


        if cnt == replanning_threshold or collision_flag:

            if cnt == replanning_threshold:
                msg = str(scenario.scenario_id) + (f": Goal not reached after {replanning_threshold} replanning cycles"
                                                   f"  -- scenario_problems: {scenario_problems.get_msg_summary()}\n")
            else:
                msg = str(scenario.scenario_id) + f": Collision at step {collision_status.time_step} with ids {collision_status.obstacle_ids} -- scenario_problems: {scenario_problems.get_msg_summary()}\n"

            if save_report:
                with open(summary_file, "a") as f:
                    f.writelines([msg])

                save_path = os.path.join(save_dir, str(scenario.scenario_id))

            else:
                save_path = None

            visualize_idm_trajectory(
                scenario=scenario,
                planning_problem=planning_problem,
                idm_path=reference_path,
                idm_trajectory=idm_planner.trajectory_over_scenario,
                idm_config=config,
                save_img=save_img,
                save_path=save_path
            )

            if save_img:
                make_gif(
                    path_to_img_dir=save_path,
                    scenario_name=str(scenario.scenario_id),
                    num_imgs=idm_planner.trajectory_over_scenario.num_time_steps
                )

            fail_cnt += 1

    if save_report:
        with open(summary_file, "a") as f:
            f.writelines([f"{fail_cnt / len(filenames)}% failed"])

    print(f"{fail_cnt / len(filenames)}% failed")


if __name__ == "__main__":

    dir_path = "/home/tmasc/projects/cr-idm-planner/scenarios_2020a/planner"
    save_dir = "/home/tmasc/projects/cr-idm-planner/scenario_2020a_output"
    filenames = sorted(os.listdir(dir_path))
    print(f"Found {len(filenames)} scenarios.")

    main(
        filenames=filenames,
        dir_path=dir_path,
        save_dir=save_dir,
        replanning_threshold=10,
        save_img=True,
        save_report=True
    )






