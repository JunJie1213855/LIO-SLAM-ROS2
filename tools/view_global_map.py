#!/usr/bin/env python3
"""Open a saved point-cloud map."""

if __package__:
    from .core.global_map import main
else:
    from core.global_map import main


if __name__ == '__main__':
    main()
