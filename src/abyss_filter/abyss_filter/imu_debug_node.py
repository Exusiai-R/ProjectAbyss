#!/usr/bin/env python3
"""Deprecated compatibility entrypoint for the legacy IMU debug executable."""


def main(args=None):
    raise SystemExit(
        'Legacy IMU debug executable is deprecated. Use /abyss/debug/summary from abyss_io_node.'
    )


if __name__ == '__main__':
    main()
