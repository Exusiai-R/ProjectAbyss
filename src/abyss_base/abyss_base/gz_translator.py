#!/usr/bin/env python3
"""Deprecated compatibility entrypoint for the unified sim IO mode."""

from .abyss_io_node import main as io_main


def main(args=None):
    injected_args = list(args or []) + ['--ros-args', '-p', 'mode:=sim']
    io_main(injected_args)


if __name__ == '__main__':
    main()
