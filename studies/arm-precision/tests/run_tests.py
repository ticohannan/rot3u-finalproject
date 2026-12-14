"""Run the arm precision study's tests without pytest: python tests/run_tests.py"""
import runpy, sys
from pathlib import Path
sys.argv = [sys.argv[0]]
runpy.run_path(str(Path(__file__).with_name("test_armprec.py")), run_name="__main__")
