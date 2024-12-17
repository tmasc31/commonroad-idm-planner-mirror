import unittest
from pathlib import Path
import os
from verifiy_scenarios import main



class TestMain(unittest.TestCase):
    """Tests main verify scenario script planner script"""

    def test_main(self):
        path_scenarios = Path(__file__).parents[1] / "scenarios"
        cr_files = sorted(os.listdir(path_scenarios))[0:3]

        main(
            filenames=cr_files,
            dir_path=path_scenarios,
            save_dir=None,
            save_img=False,
            save_report=False
        )