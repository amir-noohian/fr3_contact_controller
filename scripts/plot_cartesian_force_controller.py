#!/usr/bin/env python3
"""Plot force tracking from a Cartesian force controller recording."""

from _cartesian_tracking import main


if __name__ == "__main__":
    main("/cartesian_force_controller/force_tracking", __doc__)
