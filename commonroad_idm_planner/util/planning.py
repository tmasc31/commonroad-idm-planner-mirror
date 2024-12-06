import warnings
import logging

from commonroad.common.util import Interval
from commonroad.planning.goal import GoalRegion
from commonroad.planning.planning_problem import PlanningProblem
from commonroad.scenario.state import InitialState
from commonroad.geometry.shape import Rectangle

from commonroad_idm_planner.idm_trajectory import IDMState


def sanity_check_planning_problem(
        planning_problem: PlanningProblem,
        time_threshold: int = 50
) -> bool:
    """
    Checks some common mistakes in planning problem description
    :param planning_problem: cr planning problem
    :return: True if sane
    """
    logger = logging.getLogger("cr_idm.util.planning")

    # TODO: switch to logger
    sane: bool = True

    if not hasattr(planning_problem.goal.state_list[0], "position"):
        logger.warning(f"planning problem {planning_problem.planning_problem_id} does not have a goal position")
        sane = False
    else:
        pass

    if isinstance(planning_problem.goal.state_list[0].time_step, Interval):
        if planning_problem.goal.state_list[0].time_step.length < time_threshold:
            logger.warning(
                f"planning problem {planning_problem.planning_problem_id} "
                f"has small goal time interval of {planning_problem.goal.state_list[0].time_step.length}"
            )
            sane = False
        else:
            pass
    else:
        pass

    return sane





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





