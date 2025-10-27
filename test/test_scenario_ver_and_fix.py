import unittest
from pathlib import Path
import os

# own code base
from verifiy_scenarios import main as verify_main
from run_fix_scenario import main as fix_main
from commonroad_idm_planner.idm_easy_api import verify_scenario_xml, fix_scenario_and_save_adjusted_scenarios



class TestMain(unittest.TestCase):
    """Tests main verify scenario script planner script"""

    def test_main(self):
        path_scenarios = Path(__file__).parents[1] / "scenarios"
        cr_files = sorted(os.listdir(path_scenarios))

        verify_main(
            filenames=cr_files[0:3],
            dir_path=path_scenarios,
            save_dir=None,
            save_img=False,
            save_report=False
        )

        not_woking = [
            "USA_Peach-2_1_T-1.xml",
            "DEU_AachenFrankenburg-1_2621353_T-21698.xml"
        ]

        for filename in cr_files:
            if filename in not_woking:
                continue

            with self.subTest(msg=f"Testing scenario: {filename} fixing script", filename=filename):
                fix_main(
                    filepath= path_scenarios / filename,
                    savepath= path_scenarios / filename,
                    save_scenario=False
                )

            # fapi
            with self.subTest(msg=f"Testing scenario: {filename} fapi verfiy", filename=filename):
                verify_scenario_xml(
                    path_to_xml=path_scenarios / filename,
                )

            with self.subTest(msg=f"Testing scenario: {filename} fapi verfiy", filename=filename):
                fix_scenario_and_save_adjusted_scenarios(
                    path_to_xml=path_scenarios / filename,
                    save_path=path_scenarios / filename,
                    save_scenario=False
                )



