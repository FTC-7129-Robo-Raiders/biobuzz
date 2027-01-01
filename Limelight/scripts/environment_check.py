# A simple snap script that just prints out Python environment information
# This is useful for developing snap scripts so you know exactly what is/isn't
# available in the Python ecosystem on the Limelight

import sys
from importlib.metadata import packages_distributions, version
from typing import Any

import apriltag
import cv2
import numpy as np


def get_apriltag_version():
    try:
        distribution_name = packages_distributions()[apriltag.__name__][0]
        return version(distribution_name)
    except Exception:  # noqa: BLE001
        return "Version could not be determined for apriltag"


def print_version(image: Any, line_number: int, label: str, version: Any):
    """Draw the version strings onto the output image. This is a simple way
    to get output on the screen since the Limelight won't output normal 'print' statements
    anywhere visible"""
    text = f"{label}: {version}"
    line_y_offset = 30 * line_number
    cv2.putText(
        image, text, (10, line_y_offset), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2
    )


def runPipeline(image, _):
    # Python version includes extra metadata; using split returns just version number
    python_version = sys.version.split()[0]
    print_version(image, 1, "Python", python_version)

    numpy_version = np.__version__
    print_version(image, 2, "numpy", numpy_version)

    opencv_version = cv2.__version__
    print_version(image, 3, "opencv", opencv_version)

    apriltag_version = get_apriltag_version()
    print_version(image, 4, "apriltag", apriltag_version)

    # Just return the values compatible with the expected SnapScript response type
    largestContour = np.array([[]])
    llpython = [0, 0, 0, 0, 0, 0, 0, 0]
    return largestContour, image, llpython
