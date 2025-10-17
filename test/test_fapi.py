import unittest
import os
import os.path
from pathlib import Path

# commonroad
from commonroad.common.file_reader import CommonRoadFileReader
from commonroad.planning.planning_problem import PlanningProblem

# own code base
from commonroad_idm_planner.idm_trajectory import IDMTrajectory
from commonroad_idm_planner.idm_easy_api import solve_planning_problem, solve_planning_problem_and_get_trajectory, solve_planning_problem_and_plot_results



class TestFapi(unittest.TestCase):
    """Tests fapi"""

    def test_fapi(self):
        path_scenarios = Path(__file__).parents[1] / "scenarios"
        cr_files = os.listdir(path_scenarios)


        for filename in cr_files:
            with self.subTest(msg=f"Testing scenario: {filename} with minmum curvature fapi", filename=filename):
                path_file = path_scenarios / filename
                scenario, planning_problem_set = CommonRoadFileReader(path_file).open()
                planning_problem: PlanningProblem = list(planning_problem_set.planning_problem_dict.values())[0]
                idm_planner = solve_planning_problem(
                    scenario=scenario,
                    planning_problem=planning_problem
                )
                if len(idm_planner.trajectory_over_scenario.state_list) < 2:
                    raise ValueError(f"IDM Trajectory contains "
                                     f"only {len(idm_planner.trajectory_over_scenario.state_list)} steps"
                                     )

                if idm_planner.input_trajectory_over_scenario is None:
                    raise ValueError("IDM Input Trajectory is None")
                elif len(idm_planner.input_trajectory_over_scenario) != len(idm_planner.trajectory_over_scenario.state_list) -1:
                    raise ValueError("IDM State and Input trajectrory have missmatching length")


    def test_visualization(self):
        path_scenario = Path(__file__).parents[1] / "scenarios" / "ZAM_Tjunction-1_171_T-1.xml"
        scenario, planning_problem_set = CommonRoadFileReader(path_scenario).open()
        planning_problem: PlanningProblem = list(planning_problem_set.planning_problem_dict.values())[0]
        idm_planner = solve_planning_problem_and_plot_results(
            scenario=scenario,
            planning_problem=planning_problem,
            no_plots=False,
            save_path=None,
            create_gif=False
        )

    def test_return_traj(self):
        path_scenario = Path(__file__).parents[1] / "scenarios" / "ZAM_Tjunction-1_171_T-1.xml"
        scenario, planning_problem_set = CommonRoadFileReader(path_scenario).open()
        planning_problem: PlanningProblem = list(planning_problem_set.planning_problem_dict.values())[0]
        idm_trajectory = solve_planning_problem_and_get_trajectory(
            scenario=scenario,
            planning_problem=planning_problem
        )

        if not isinstance(idm_trajectory, IDMTrajectory):
            raise TypeError(f"IDM Trajectory is of type {type(idm_trajectory)} not IDMTrajectory")
