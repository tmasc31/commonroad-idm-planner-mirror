import glob
import os
import logging

from commonroad_idm_planner.idm_easy_api import verify_scenario_xml, fix_scenario_and_save_adjusted_scenarios
from commonroad_idm_planner.scenario_verification.scenario_verifier import ScenarioProblems


## TODO: This is not tested properly

def remove_file(filepath: str) -> None:
    print(f"removing file {filepath}")
    os.remove(filepath)


def main(path):
    logging.basicConfig(level=logging.ERROR)

    problem_cnt = 0
    no_prob_cnt = 0
    error_cnt = 0
    complete_cnt = 0

    for filepath in glob.glob(path, recursive=True):
        if os.path.isdir(filepath):
            continue

        complete_cnt += 1
        if complete_cnt % 50 == 0:
            print(f"{complete_cnt}")

        try:
            #scenario_fix_report, scenario_problems = fix_scenario_and_save_adjusted_scenarios(
            #    path_to_xml=filepath,
            #    save_path=filepath,
            #    save_scenario=True
            #)

            scenario_problems: ScenarioProblems = verify_scenario_xml(filepath)


            if scenario_problems.no_problems:
                no_prob_cnt += 1
            else:
                #remove_file(filepath)
                problem_cnt += 1
        except:
            #remove_file(filepath)
            error_cnt += 1


    print(f"{no_prob_cnt/(problem_cnt + no_prob_cnt + error_cnt)} with usable {no_prob_cnt}")


if __name__ == "__main__":
    path = "/home/tmasc/projects/cr-scenarios/commonroad-scenarios/scenarios_2020a/**"
    main(path)