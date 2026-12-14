"""Run ``python -m lidarslam`` with the lidarslam package of DIR (development, roadmap).

  python3 -I with_module.py DIR live ...

DIR holds a ``lidarslam`` package: the installed one with modules replaced by the repository's,
to measure a change before it is in a release.
"""

import runpy
import sys

if __name__ == '__main__':
    sys.path.insert(0, sys.argv[1])
    sys.argv = ['lidarslam'] + sys.argv[2:]
    runpy.run_module('lidarslam', run_name='__main__', alter_sys=True)
