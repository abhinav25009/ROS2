"""AHPPA navigation package. The node scripts import `core.*` and `planners.*` as top-level
packages (as they do in the repository), so this directory goes on sys.path."""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
