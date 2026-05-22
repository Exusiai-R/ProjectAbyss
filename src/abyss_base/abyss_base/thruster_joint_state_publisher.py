#!/usr/bin/env python3
"""Deprecated compatibility entrypoint.

Zero thruster joint states are now published by ``abyss_io_node``.
"""

from .abyss_io_node import main


if __name__ == '__main__':
    main()
