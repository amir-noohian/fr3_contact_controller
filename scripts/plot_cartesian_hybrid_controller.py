#!/usr/bin/env python3
"""Plot force and X tracking from a Cartesian hybrid controller recording."""

from _cartesian_tracking import main


if __name__ == "__main__":
    main("/cartesian_hybrid_controller/force_tracking", __doc__)
