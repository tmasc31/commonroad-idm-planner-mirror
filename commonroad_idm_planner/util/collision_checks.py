import sys

import commonroad.geometry.shape
from commonroad.geometry.shape import Shape
from commonroad_dc.pycrcc import CollisionChecker, CollisionObject, ShapeGroup
from commonroad_dc.collision.collision_detection.scenario import (
    collision_object_func_dict,
    collision_checker_func_dict,

)

from commonroad.scenario.scenario import Scenario
from commonroad_dc.collision.collision_detection.minkowski_sum import minkowski_sum_circle

from typing import List, Optional, Union


def create_collision_object_dict():
    collision_object_func = {}
    if 'commonroad_dc.collision.collision_detection.scenario' in sys.modules.keys():
        collision_object_func.update(
            collision_object_func_dict)
    return collision_object_func


def create_collision_checker_dict():
    collision_checker_func = {}
    if 'commonroad_dc.collision.collision_detection.scenario' in sys.modules.keys():
        collision_checker_func.update(
            collision_checker_func_dict)
    return collision_checker_func


def create_default_params():
    params = {'minkowski_sum_circle': False,
              'minkowski_sum_circle_radius': 1.0,
              'resolution': 16}
    return params


def create_collision_checker(scenario: Scenario) -> CollisionChecker:
    """
    Function to convert a commonroad-io scenario to a C++ collision checker.

    :param scenario: the commonroad-io scenario
    :return: Returns the C++ collision checker
    """
    params = create_default_params()
    collision_checker_func = create_collision_checker_dict()

    return collision_checker_func[type(scenario)](scenario, params)


def create_collision_object_from_list(cr_shape_list: List[Shape]) -> List[CollisionObject]:
    """
    convert list of cr shapes to to collision checker
    :return: Returns list of collision checker objects
    """

    params = create_default_params()
    collision_objects = list()
    for shape in cr_shape_list:
        collision_objects.append(create_collision_object_from_cr_shape(shape, params))
    return collision_objects


def create_collision_object_from_cr_shape(
        cr_shape: Union[Shape, ShapeGroup],
        params: Optional[dict]
) -> CollisionObject:

    if params is None:
        params = create_default_params()

    collision_object_func = create_collision_object_dict()

    if (
            isinstance(cr_shape, commonroad.geometry.shape.Shape)
            and params['minkowski_sum_circle']
            and not isinstance(cr_shape, commonroad.geometry.shape.ShapeGroup)
    ):
        shape = minkowski_sum_circle(cr_shape, params['minkowski_sum_circle_radius'], params['resolution'])
        return collision_object_func[type(shape)](shape, params)
    else:
        return collision_object_func[type(cr_shape)](cr_shape, params)

