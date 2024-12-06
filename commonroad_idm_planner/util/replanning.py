import numpy as np
from commonroad.planning.goal import GoalRegion
from commonroad.planning.planning_problem import PlanningProblem
from commonroad.scenario.state import InitialState

from commonroad_idm_planner.idm_trajectory import IDMState


class PlanningProblemFactory:

    @staticmethod
    def planning_problem_from_idm_state(
            idm_state: IDMState,
            goal_region: GoalRegion,
            planning_problem_id: int
    ) -> PlanningProblem:
        new_init_state = InitialState(
            position=idm_state.position,
            velocity=idm_state.velocity,
            acceleration=idm_state.acceleration,
            time_step=idm_state.time_step,
            orientation=idm_state.orientation,
            yaw_rate=0,
            slip_angle=0
        )

        return PlanningProblem(
            planning_problem_id=planning_problem_id,
            initial_state=new_init_state,
            goal_region=goal_region
        )





