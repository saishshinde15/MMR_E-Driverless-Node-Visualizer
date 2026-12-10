"""Allow running the graph viewer via `python3 -m mmr_ros_graph`."""

import sys

from mmr_ros_graph.app import main

if __name__ == '__main__':
    sys.exit(main())
