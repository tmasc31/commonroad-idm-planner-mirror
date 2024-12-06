from dataclasses import dataclass



@dataclass
class IDMConfig:
    v_desired: float
    safe_time_headway: float
    maximum_acceleration: float
    desired_deceleration: float
    acceleration_exponent: float
    jam_distance_zero: float
    jam_distance_one: float
    vehicle_length: float
    vehicle_width: float
    planning_horizon: int


class IDMConfigFactory:
    """
    IDM Config Factory
    """

    @staticmethod
    def generate_default_config() -> IDMConfig:
        return IDMConfig(
            v_desired=30,
            safe_time_headway=1.6,
            maximum_acceleration=0.73,
            desired_deceleration=1.67,
            acceleration_exponent=4,
            jam_distance_zero=2,
            jam_distance_one=0,
            vehicle_length=5,
            vehicle_width=1.8,
            planning_horizon=10
        )

    @staticmethod
    def generate_custom_config(
        v_desired: float,
        safe_time_headway: float,
        maximum_acceleration: float,
        desired_deceleration: float,
        acceleration_exponent: float,
        jam_distance_zero: float,
        jam_distance_one: float,
        vehicle_length: float,
        vehicle_width: float,
        planning_horizon: int
    ) -> IDMConfig:
        return IDMConfig(
            v_desired=v_desired,
            safe_time_headway=safe_time_headway,
            maximum_acceleration=maximum_acceleration,
            desired_deceleration=desired_deceleration,
            acceleration_exponent=acceleration_exponent,
            jam_distance_zero=jam_distance_zero,
            jam_distance_one=jam_distance_one,
            vehicle_length=vehicle_length,
            vehicle_width=vehicle_width,
            planning_horizon=planning_horizon
        )

    @staticmethod
    def generate_custom_config_symbols(
            v_0: float,
            T: float,
            a: float,
            b: float,
            delta: float,
            s0: float,
            s1: float,
            l: float,
            w: float,
            planning_hoirzon: int
    ) -> IDMConfig:
        return IDMConfig(
            v_desired=v_0,
            safe_time_headway=T,
            maximum_acceleration=a,
            desired_deceleration=b,
            acceleration_exponent=delta,
            jam_distance_zero=s0,
            jam_distance_one=s1,
            vehicle_length=l,
            vehicle_width=w,
            planning_horizon=planning_hoirzon
        )






