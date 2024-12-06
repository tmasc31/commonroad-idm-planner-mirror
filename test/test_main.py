import unittest
from pathlib import Path
import os
from run_planner import main



class TestMain(unittest.TestCase):
    """Tests main run planner script"""

    def test_main(self):
        path_scenarios = Path(__file__).parents[1] / "scenarios"
        cr_files = os.listdir(path_scenarios)


        for filename in cr_files:
            with self.subTest(msg=f"Testing scenario: {filename} with minmum curvature fapi", filename=filename):
                path_file = path_scenarios / filename
                main(
                    scenario_path=path_file,
                    show_plots=False,
                    save_img=False
                )


    def test_visualization(self):
        path_scenario = Path(__file__).parents[1] / "scenarios" / "ZAM_Tjunction-1_171_T-1.xml"
        main(
            scenario_path=path_scenario,
            save_img=False
        )
