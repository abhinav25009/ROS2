"""Console entry points: run the repository's node scripts unchanged, as __main__."""
import os
import runpy
import sys

from ahppa_nav import HERE


def _run(rel):
    path = os.path.join(HERE, rel)
    sys.argv[0] = path
    runpy.run_path(path, run_name='__main__')


def navigator():
    _run('planners/navigator_astar.py')


def cloud_merger():
    _run('core/cloud_merger.py')


def tf_broadcaster_360():
    _run('core/tf_broadcaster_360.py')


def pose_bridge():
    _run('core/px4_pose_bridge.py')


def sim_vio():
    _run('core/sim_vio.py')
