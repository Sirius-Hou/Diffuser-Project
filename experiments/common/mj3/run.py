"""Run a script with the mj3 shims installed:  python -m experiments.common.mj3.run SCRIPT [ARGS...]"""
import os
import runpy
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
sys.path.insert(0, REPO)
from experiments.common.mj3 import install  # noqa: E402

if __name__ == '__main__':
    install()
    script = sys.argv[1]
    sys.argv = sys.argv[1:]
    sys.path.insert(0, os.path.dirname(os.path.abspath(script)))
    runpy.run_path(script, run_name='__main__')
