from commonroad_route_planner.reference_path import ReferencePath
from matplotlib import pyplot as plt


from commonroad.planning.planning_problem import PlanningProblem
from commonroad.scenario.scenario import Scenario
from yaml import warnings

from commonroad_idm_planner.configuration.planner_config import IDMConfig
from commonroad_idm_planner.idm_trajectory import IDMTrajectory


import copy

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.colors import rgb2hex, Normalize
from matplotlib import cm
from mpl_toolkits.axes_grid1 import make_axes_locatable

# commonroad
from commonroad.geometry.shape import Circle
from commonroad.visualization.mp_renderer import MPRenderer
from commonroad.scenario.scenario import Scenario

# typing
from typing import List, Tuple



def visualize_physics(
    idm_trajectory: IDMTrajectory,
    idm_config: IDMConfig,
    threshold_plot_v_max: float = 3.0,
    threshold_plot_acc_max: float = 0.5,
    threshold_plot_decel_max: float = 0.5
) -> None:

    visualize_velocity_over_time(
        idm_trajectory=idm_trajectory,
        idm_config=idm_config,
        threshold_plot_v_max=threshold_plot_v_max
    )

    visualize_acceleration_over_time(
        idm_trajectory=idm_trajectory,
        idm_config=idm_config,
        threshold_plot_accel_max=threshold_plot_acc_max,
        threshold_plot_decel_max=threshold_plot_decel_max
    )

    visualize_jerk_over_time(idm_trajectory=idm_trajectory)



def visualize_velocity_over_time(
        idm_trajectory: IDMTrajectory,
        idm_config: IDMConfig,
        threshold_plot_v_max: float = 3.0
) -> None:

    time_steps: List[int] = [step for step, state in idm_trajectory.state_dict.items()]
    velocities: List[float] = [state.velocity for step, state in idm_trajectory.state_dict.items()]
    v_max: np.ndarray = np.ones((len(time_steps), ), dtype=float) * idm_config.v_desired

    plt.cla()
    plt.plot(time_steps, velocities, 'blue', label="vel.")
    plt.xlabel("Time steps")

    # plot v_max if a value gets close to it
    if abs(max(velocities) - idm_config.v_desired) < threshold_plot_v_max:
        plt.plot(time_steps, v_max, 'red', label="max. vel")

    plt.ylabel("Long. velocity [m/s]")
    plt.title("Longitudinal velocity over time")
    plt.legend()
    plt.show()


def visualize_acceleration_over_time(
        idm_trajectory: IDMTrajectory,
        idm_config: IDMConfig,
        threshold_plot_accel_max: float = 0.5,
        threshold_plot_decel_max: float = 0.5
) -> None:

    time_steps: List[int] = [step for step, state in idm_trajectory.state_dict.items()]
    accelerations: List[float] = [state.acceleration for step, state in idm_trajectory.state_dict.items()]
    a_max: np.ndarray = np.ones((len(time_steps), ), dtype=float) * idm_config.maximum_acceleration
    b_max: np.ndarray = np.ones((len(time_steps), ), dtype=float) * - idm_config.desired_deceleration

    plt.cla()
    plt.plot(time_steps, accelerations, 'blue', label="accel.")
    plt.xlabel("Time steps")

    # plot v_max if a value gets close to it
    if abs(max(a_max) - idm_config.maximum_acceleration) < threshold_plot_accel_max:
        plt.plot(time_steps, a_max, 'red', label="max. accel")

    if abs(max(b_max) - idm_config.desired_deceleration) < threshold_plot_decel_max:
        plt.plot(time_steps, b_max, 'red', label="max. deccel")


    plt.ylabel("Long. acceleration [m/s^2]")
    plt.title("Longitudinal acceleration over time")
    plt.legend()
    plt.show()


def visualize_jerk_over_time(
        idm_trajectory: IDMTrajectory,
) -> None:

    time_steps: List[int] = [step for step, state in idm_trajectory.state_dict.items()]
    accelerations: List[float] = [state.acceleration for step, state in idm_trajectory.state_dict.items()]


    jerk: List[float] = list()

    for idx in range(len(accelerations) - 1):
        delta_a: float = accelerations[idx + 1] - accelerations[idx]
        delta_t: float = time_steps[idx + 1] - accelerations[idx]
        if(delta_t > 0):
            j: float = delta_a / delta_t
            jerk.append(j)
        else:
            raise ValueError("encountered delta t of 0s, cannot compute jerk")


    plt.cla()
    plt.plot(time_steps[:-1], jerk, 'blue', label="jerk")
    plt.xlabel("Time steps")


    plt.ylabel("Long. jerk [m/s^3]")
    plt.title("Longitudinal jerk over time")
    plt.legend()
    plt.show()






