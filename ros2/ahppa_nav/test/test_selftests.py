"""The repository's ROS-free self-tests (planner portfolio, Lazy Theta*, v2, v3 memory) and a
profiler smoke run, executed as part of `colcon test`."""
import os
import subprocess
import sys

import pytest

PKG = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'ahppa_nav')
AHPPA = os.path.join(PKG, 'planners', 'ahppa')
ENV = dict(os.environ, AHPPA_LOG_DIR='/tmp/ahppa_test_logs', PYTHONDONTWRITEBYTECODE='1')


@pytest.mark.parametrize('name', ['selftest.py', 'selftest_theta.py', 'selftest_portfolio.py',
                                  'selftest_v2.py', 'selftest_v3.py', 'selftest_s30.py'])
def test_selftest(name):
    r = subprocess.run([sys.executable, name], cwd=AHPPA, env=ENV, capture_output=True, text=True,
                       timeout=600)
    assert r.returncode == 0, r.stdout[-3000:] + r.stderr[-3000:]
    assert '[FAIL]' not in r.stdout, [ln for ln in r.stdout.splitlines() if '[FAIL]' in ln]


def test_profiler_smoke(tmp_path):
    out = tmp_path / 'prof.json'
    r = subprocess.run([sys.executable, os.path.join(PKG, 'profile_nav.py'), '--reps', '3', '--json', str(out)],
                       env=ENV, capture_output=True, text=True, timeout=600)
    assert r.returncode == 0, r.stderr[-3000:]
    assert out.exists() and 'plan.v31' in out.read_text()
