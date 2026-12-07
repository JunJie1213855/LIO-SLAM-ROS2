#!/usr/bin/env python3
"""Open the offline RPGO GUI."""

if __package__:
    from .core.rpgo_offline import main
else:
    from core.rpgo_offline import main


if __name__ == '__main__':
    main()
