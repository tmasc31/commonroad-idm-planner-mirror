import unittest
from pathlib import Path
import os
from run_planner import main



class TestFreeRoad(unittest.TestCase):
    """Tests main run planner script"""

    def test_free_road(self):
        path_scenario = Path(__file__).parents[1] / "scenarios" / "DEU_Test-1_1_T-1_ohne_dyn.xml"
        main(
            scenario_path=path_scenario,
            show_plots=False,
            save_img=False
        )

