#!/usr/bin/env python3
"""Deprecated compatibility entrypoint.

Use ``ros2 run abyss_base abyss_io_node --ros-args -p mode:=real``.
"""

from .abyss_io_node import main


if __name__ == '__main__':
    main()
