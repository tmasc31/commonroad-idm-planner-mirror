from pathlib import Path
import logging
from commonroad_idm_planner.scenario_verification.scenario_fixer import ScenarioFixer, ScenarioFixerReport



from typing import Union


def main(
        filepath: Union[str, Path],
        savepath: Union[str, Path],
        save_scenario: bool = True
) -> None:

    logging.basicConfig(level=logging.INFO)
    scenario_fixer: ScenarioFixer = ScenarioFixer()
    scenario_fixer_report, scenario_problems = scenario_fixer.fix_scenario(
        path_to_xml=filepath,
        save_path_xml=savepath,
        save_scenario=save_scenario
    )

    print(f"{scenario_problems} \n\n")
    print(f"{scenario_fixer_report}")


if __name__ == "__main__":
    filepath = "/home/tmasc/projects/cr-idm-planner/commonroad-idm-planner/scenarios/ZAM_Tutorial_Urban-3_2.xml"
    savepath = "/home/tmasc/projects/cr-idm-planner" + "/ZAM_Tutorial_Urban-3_2.xml"
    main(
        filepath=filepath,
        savepath=savepath
    )








