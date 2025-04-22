import unittest
from pathlib import Path

# commonroad
from commonroad.common.file_reader import CommonRoadFileReader
from commonroad.planning.planning_problem import PlanningProblem

# own code base
from commonroad_idm_planner.idm_trajectory import IDMTrajectory
from commonroad_idm_planner.idm_fast_api import solve_planning_problem, solve_planning_problem_and_get_trajectory, solve_planning_problem_and_plot_results



class TestStaticObstacleBehavior(unittest.TestCase):
    """Tests static obstacle behavior"""
    path_scenario = Path(__file__).parents[1] / "scenarios" / "DEU_Test-1_1_T-1_ohne_dyn.xml"
    scenario, planning_problem_set = CommonRoadFileReader(path_scenario).open()
    planning_problem: PlanningProblem = list(planning_problem_set.planning_problem_dict.values())[0]

    def test_ignore_obstacles(self) -> None:
        """
        Test if idm ignores static obstacles
        """
        idm_planner = solve_planning_problem(
            scenario=self.scenario,
            planning_problem=self.planning_problem,
            ignore_static_obstacles=True
        )
        if not idm_planner.is_goal_reached:
            raise Exception(f"IDM Planner has not reached goal but should have")

        if not idm_planner.check_collision(one_cycle=False).collision_detected:
            raise Exception(f"IDM Planner has a collision but should not")



    def test_stop_for_stat_obs(self) -> None:
        """Test if IDM brakes for static obstacles"""
        idm_planner = solve_planning_problem(
            scenario=self.scenario,
            planning_problem=self.planning_problem,
            ignore_static_obstacles=False
        )
        if idm_planner.is_goal_reached:
            raise Exception(f"IDM Planner has reached goal but should have braked for static obstacle")

        if idm_planner.check_collision(one_cycle=False).collision_detected:
            raise Exception(f"IDM Planner has no collision but should have")

