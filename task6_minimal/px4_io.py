"""Run a named experiment through the shared ROS 2 flight node."""
import argparse
import sys

from rclpy.utilities import remove_ros_args

from psi_vtol.flight.px4_io import run
from .mission import CONFIG, STAGES, Mission


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", nargs="?", default="task6", choices=STAGES)
    parser.add_argument("--config", default=CONFIG)
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    return run(Mission(args.stage, args.config))


if __name__ == "__main__":
    sys.exit(main())
