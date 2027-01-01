"""
BIOBUZZ AprilTag Cluster Center - Limelight 3A Python SnapScript.

Detects one or more AprilTags from an alliance's BioBuzz cluster and estimates
the pose of the cluster center. One visible tag is sufficient.

Cluster layout (Manual TU03, Fig. 9-15), tag centers in inches:
    [n+0] -6.5   [n+1] -2.75   (center)   [n+2] +2.75   [n+3] +6.5

Tags are 3.25-inch squares. Cluster base IDs:
    30 = Red scoring
    34 = Red audience
    38 = Blue audience
    42 = Blue scoring

Pose-estimation overview:
    1. Detect tags and group accepted detections by cluster.
    2. Look up the known 3D sticker-corner coordinates for each tag.
    3. Undistort the observed image corners using the camera calibration.
    4. Solve the cluster pose with planar PnP, using all visible corners.
    5. Determine the center of the hive based on the location of the tags from the previous step. This
       uses a known offset from the cluster tags' center to the center of the hive.
    6. Compensate for camera pitch to calculate range/bearing/elevation to the target.

Robot inputs (llrobot):
    [0] 0 = use default alliance and camera pitch from this script.
        Nonzero = use llrobot[1] and llrobot[2] (and llrobot[3] if present).
    [1] Alliance filter: 0 = any, 1 = blue, 2 = red.
    [2] Camera pitch in degrees; positive means tilted upward.
        Outputs are corrected to a level frame, as if the camera were level.
    [3] Optional overlay/readout toggle (nonzero = draw, 0 = skip drawing).

If multiple allowed clusters are visible, the cluster containing the largest
image-space tag is selected (e.g. the closest tag)

Outputs (llpython):
    [0] Cluster base ID (-1 if none)
    [1] Number of tags seen for the cluster (0-4)
    [2] Horizontal floor distance to the target point (inches)
    [3] Bearing in degrees; "Bearing" refers to the angle of turn required to hit the target. Positive = left, Negative = right to match the FTC coordinate system
    [4] Target-point height relative to the camera lens (inches)
    [5] Elevation in degrees; positive = up
    [6] Sticker pitch in degrees
    [7] Sticker roll in degrees

Bearing convention:
    right = -range * sin(bearing)
    forward = range * cos(bearing)

All angles, inputs, and outputs are in degrees (not radians).

Originally created by Rocket Robotics, FTC 21615
Copyright (c) 2026 Maxim Vanier
Modified with usablity/readability improvements by Robo Raiders, FTC 7129
Copyright (c) 2026 FTC 7129 RoboRaiders
SPDX-License-Identifier: MIT
"""

import math

import cv2
import numpy as np
from apriltag import apriltag

# ---------------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------------

# Image shrink factor used during tag detection. Higher values are faster but
# reduce the maximum detection range. 1.0 = full resolution; 2.0 is a balance.
_decimate_factor = 1.0

# Set to 1 if the Limelight is mounted upside down. The image is rotated for
# analysis and rotated back after drawing. Also set Stream Orientation to
# upside-down in the Limelight settings.
_camera_mounted_upside_down = 0

# Defaults used when the robot is not sending runtime inputs.
_default_alliance = 0  # 0 = any, 1 = blue, 2 = red
_default_camera_pitch_in_degrees = 30.0  # Degrees; positive means tilted upward.
_default_should_draw_outputs = True  # Draw readout by default

# Point of interest relative to the cluster center, in the sticker coordinate
# frame. x points toward higher tag IDs, y toward the red strip, and z into
# the sticker. (0, 0, 0) represents the cluster center.
_target_offset_from_cluster_center = (
    0.0,
    -7.43,
    5.63,
)  # Center of hub opening, from CAD.

# Horizontal centers of the four tags, measured from the cluster center.
_tags_center_x_from_cluster_center_x = (-6.5, -2.75, 2.75, 6.5)

_tag_size_in_inches = 3.25
_half_tag_size_in_inches = _tag_size_in_inches / 2.0

_red_cluster_ids = (30, 34)
_blue_cluster_ids = (38, 42)

# Alliance code -> (display name, cluster IDs to track).
_alliance_cluster_ids = {
    0: ("Any", _red_cluster_ids + _blue_cluster_ids),
    1: ("Blue", _blue_cluster_ids),
    2: ("Red", _red_cluster_ids),
}

# Map cluster IDs to names for easier comprehension/observability
_cluster_names = {
    30: "Red Scoring",
    34: "Red Audience",
    38: "Blue Audience",
    42: "Blue Scoring",
}

# Output used when no acceptable target pose is available.
_no_target_output = [-1, 0, 0, 0, 0, 0, 0, 0]

# Readout colors (BGR).
_red_text_color = (90, 90, 255)
_blue_text_color = (255, 170, 60)
_any_text_color = (230, 230, 230)
_label_text_color = (170, 170, 170)
_value_text_color = (255, 255, 255)

# Camera calibration from default.cal, measured at 1280 x 960.
# The distortion coefficients use OpenCV's order: k1, k2, p1, p2, k3.
_calibration_width = 1280.0

_calibration_matrix = np.array(
    [
        [1221.445, 0.0, 637.226],
        [0.0, 1223.398, 502.549],
        [0.0, 0.0, 1.0],
    ]
)

_calibration_distortion = np.array(
    [
        0.17716814022120847,
        -0.4573406421907695,
        0.002752733239126054,
        0.00036002841308005,
        0.17825941966394934,
    ]
)

# Minimum detection quality. Decision margin measures how clearly the tag
# decoded; hamming is the number of corrected bits.
_min_decision_margin = 20.0
_max_hamming = 1

# OpenCV object points for each tag, in the detector's lb-rb-rt-lt order.
# All four tags lie in the same plane (z = 0), with +x right and +y down.
_tag_object_corners = [
    np.array(
        [
            [center_x - _half_tag_size_in_inches, _half_tag_size_in_inches, 0],
            [center_x + _half_tag_size_in_inches, _half_tag_size_in_inches, 0],
            [center_x + _half_tag_size_in_inches, -_half_tag_size_in_inches, 0],
            [center_x - _half_tag_size_in_inches, -_half_tag_size_in_inches, 0],
        ],
        dtype=np.float32,
    )
    for center_x in _tags_center_x_from_cluster_center_x
]

# Initialize the detector once, rather than once per frame.
april_tag_detector = apriltag("tag36h11", threads=4, decimate=_decimate_factor)

# Cache calibration matrices by image size to avoid rebuilding them per frame.
_camera_matrix_cache = {}
_camera_model_cache = {}


# ---------------------------------------------------------------------------
# Runtime settings
# ---------------------------------------------------------------------------


def get_runtime_settings(robot_settings):
    """Get robot settings from either robot inputs or script defaults.

    If the first argument is 0, that indicates using defaults (useful for testing).
    If the first argument is not 0, that indicates caller-provided settings should be used.
    """
    if len(robot_settings) >= 4 and bool(robot_settings[0]):
        alliance_code = int(robot_settings[1])
        camera_pitch = float(robot_settings[2])
        should_draw_outputs = bool(robot_settings[3])
    else:
        alliance_code = _default_alliance
        camera_pitch = _default_camera_pitch_in_degrees
        should_draw_outputs = _default_should_draw_outputs

    alliance_name, tracked_clusters = _alliance_cluster_ids.get(
        alliance_code,
        _alliance_cluster_ids[0],
    )

    return alliance_name, tracked_clusters, camera_pitch, should_draw_outputs


# ---------------------------------------------------------------------------
# Camera calibration
# ---------------------------------------------------------------------------


def camera_matrix(image_width):
    """Return the camera intrinsic matrix scaled to the current image width."""
    if image_width not in _camera_matrix_cache:
        scaled_matrix = _calibration_matrix * (image_width / _calibration_width)
        scaled_matrix[2, 2] = 1.0
        _camera_matrix_cache[image_width] = scaled_matrix

    return _camera_matrix_cache[image_width]


def camera_model(image_width, image_height):
    """
    Return (camera matrix, distortion coefficients) for the analyzed image.

    When _camera_mounted_upside_down is enabled, the analyzed image is rotated 180 degrees.
    This moves the principal point to the opposite side of the image and
    changes the signs of the tangential distortion coefficients (p1 and p2).
    """
    cache_key = (image_width, image_height, _camera_mounted_upside_down)

    if cache_key not in _camera_model_cache:
        matrix = camera_matrix(image_width).copy()
        distortion = _calibration_distortion.copy()

        if _camera_mounted_upside_down:
            matrix[0, 2] = (image_width - 1) - matrix[0, 2]
            matrix[1, 2] = (image_height - 1) - matrix[1, 2]
            distortion[2:4] = -distortion[2:4]

        _camera_model_cache[cache_key] = (matrix, distortion)

    return _camera_model_cache[cache_key]


# ---------------------------------------------------------------------------
# Coordinate transformations and target measurements
# ---------------------------------------------------------------------------


def camera_to_level(vector, camera_pitch_radians):
    """
    Adjust a 3D point or direction from the camera's tilted view to a flat,
    floor-aligned view by undoing upward camera pitch.

    Input (camera frame): x = right, y = down, z = forward along the lens.
    Output (level frame): x = right, y = up, z = forward parallel to the floor.

    Assumes the camera has no sideways roll relative to the floor.
    """
    right = vector[0]
    up = -vector[1]
    forward = vector[2]

    cos_pitch = math.cos(camera_pitch_radians)
    sin_pitch = math.sin(camera_pitch_radians)

    level_up = up * cos_pitch + forward * sin_pitch
    level_forward = forward * cos_pitch - up * sin_pitch

    return right, level_up, level_forward


def calculate_target_measurements(target_in_camera_frame, camera_pitch):
    """
    Turn a 3D target point (in inches from the camera) into aiming numbers
    relative to a flat, level floor:

    - horizontal_range: straight-line distance across the floor to the target
    - bearing: left/right turn angle needed to face it (degrees, positive = left)
    - height: how high the target is above or below the lens (inches)
    - elevation: up/down tilt angle from the lens to the target (degrees, + = up)
    """
    pitch_radians = math.radians(camera_pitch)

    right, height, forward = camera_to_level(
        target_in_camera_frame,
        pitch_radians,
    )

    horizontal_range = math.hypot(right, forward)
    bearing = math.degrees(math.atan2(-right, forward))
    elevation = math.degrees(math.atan2(height, forward))

    return horizontal_range, bearing, height, elevation


def calculate_sticker_pitch(rotation_matrix, camera_pitch):
    """
    Find how far the sticker's printed face is tilted away from pointing
    straight down, relative to a flat floor (in degrees).

    Positive means the face is tilted toward the camera; 0 means straight
    down; 90 means facing straight forward (vertical).
    """
    sticker_normal = -rotation_matrix[:, 2]

    _, normal_up, normal_forward = camera_to_level(
        sticker_normal,
        math.radians(camera_pitch),
    )

    return math.degrees(math.atan2(-normal_forward, -normal_up))


# ---------------------------------------------------------------------------
# AprilTag detection and cluster selection
# ---------------------------------------------------------------------------


def get_cluster_base_id(tag_id):
    """
    Find the first (lowest) AprilTag ID in the 4-tag cluster that contains
    tag_id.

    Clusters start at ID 30 and step by 4 (30 to 33, 34 to 37, 38 to 41, 42 to 45).
    E.g. tag 36 maps to cluster base ID 34, tag 45 maps to cluster base id 42, etc.
    """
    return 30 + ((tag_id - 30) // 4) * 4


def _draw_tag_outline(image, image_corners, color_bgr, thickness):
    """Draw a closed polygon around a single detected AprilTag in image space."""
    cv2.polylines(
        image,
        [image_corners.astype(np.int32)],
        isClosed=True,
        color=color_bgr,
        thickness=thickness,
    )


def detect_clusters(gray_image, image, tracked_clusters, draw_overlays=True):
    """
    Find AprilTags belonging to the requested clusters, filter out low-confidence
    reads, and group matching 3D/2D corner pairs for pose estimation.

    Parameters:
        gray_image: Grayscale frame passed to the AprilTag detector.
        image: Color frame used only for optional debug outlines.
        tracked_clusters: Cluster base IDs to keep (e.g., (30, 34) for Red).
        draw_overlays: If True, draw orange outlines on rejected tags and
            green outlines on accepted tags.

    Returns:
        dict[int, tuple[list[np.ndarray], list[np.ndarray]]]:
            Maps each cluster base ID to (object_corners_list, image_corners_list),
            where each entry is a 4x3 (3D sticker) or 4x2 (2D pixel) corner array
            for one visible tag.
    """
    clusters = {}

    for detection in april_tag_detector.detect(gray_image):
        tag_id = detection["id"]
        cluster_id = get_cluster_base_id(tag_id)

        if cluster_id not in tracked_clusters:
            continue

        image_corners = np.asarray(detection["lb-rb-rt-lt"], dtype=np.float32)

        is_weak_detection = detection["margin"] < _min_decision_margin or detection["hamming"] > _max_hamming
        if is_weak_detection:
            if draw_overlays:
                _draw_tag_outline(image, image_corners, color_bgr=(0, 140, 255), thickness=1)
            continue

        # Offset within the 4-tag cluster (0..3) selects that tag's known 3D corners.
        tag_offset = tag_id - cluster_id
        object_corners, detected_corners = clusters.setdefault(cluster_id, ([], []))
        object_corners.append(_tag_object_corners[tag_offset])
        detected_corners.append(image_corners)

        if draw_overlays:
            _draw_tag_outline(image, image_corners, color_bgr=(0, 255, 0), thickness=2)

    return clusters


def select_closest_cluster(clusters):
    """
    Select the cluster containing the largest detected tag in the image.

    Image-space contour area is used as a proxy for distance, matching the
    original selection behavior.
    """
    return max(
        clusters,
        key=lambda cluster_id: max(cv2.contourArea(corners) for corners in clusters[cluster_id][1]),
    )


# ---------------------------------------------------------------------------
# Cluster pose estimation
# ---------------------------------------------------------------------------


def estimate_cluster_pose(object_corners, image_corners, camera_matrix, distortion):
    """
    Estimate the cluster's pose relative to the camera using planar PnP.

    All visible tag corners are included in one solve. The camera matrix is
    the identity because image points have already been undistorted into
    normalized camera coordinates.

    With multiple visible tags, refine the initial IPPE solution using
    Levenberg-Marquardt over all observed corners.

    Returns:
        (success, rotation_vector, translation_vector)
    """
    all_image_corners = np.vstack(image_corners).reshape(-1, 1, 2)

    normalized_image_points = cv2.undistortPoints(
        all_image_corners,
        camera_matrix,
        distortion,
    )

    all_object_points = np.vstack(object_corners)

    identity_camera_matrix = np.eye(3)

    success, rotation_vector, translation = cv2.solvePnP(
        all_object_points,
        normalized_image_points,
        identity_camera_matrix,
        None,
        flags=cv2.SOLVEPNP_IPPE,
    )

    if not success:
        return False, rotation_vector, translation

    if len(object_corners) > 1:
        rotation_vector, translation = cv2.solvePnPRefineLM(
            all_object_points,
            normalized_image_points,
            identity_camera_matrix,
            None,
            rotation_vector,
            translation,
        )

    return True, rotation_vector, translation


def calculate_target_point(rotation_matrix, translation):
    """
    Transform the target offset from the cluster coordinate frame into the
    camera coordinate frame.
    """
    return rotation_matrix @ np.array(_target_offset_from_cluster_center) + translation


# ---------------------------------------------------------------------------
# Diagnostic drawing
# ---------------------------------------------------------------------------


def draw_readout(image, alliance, camera_pitch, output):
    """Draw a formatted summary of the llpython output in the lower-left."""
    image_scale = image.shape[1] / 640.0
    font = cv2.FONT_HERSHEY_SIMPLEX
    font_scale = 0.45 * image_scale
    thickness = max(1, round(image_scale))

    line_height = int(20 * image_scale)
    padding = int(8 * image_scale)

    (
        cluster_id,
        tag_count,
        target_range,
        bearing,
        target_height,
        elevation,
        sticker_pitch,
        roll,
    ) = output

    if cluster_id in _red_cluster_ids or (cluster_id < 0 and alliance == "RED"):
        color = _red_text_color
    elif cluster_id in _blue_cluster_ids or (cluster_id < 0 and alliance == "BLUE"):
        color = _blue_text_color
    else:
        color = _any_text_color

    def format_value(value, decimal_places, unit):
        rounded_value = round(value, decimal_places) + 0.0
        return f"{rounded_value:+.{decimal_places}f} {unit}"

    if cluster_id < 0:
        header = f"{alliance} ALLIANCE  -  no cluster   cam pitch {camera_pitch:+.1f}"
        rows = []
    else:
        orientation = "upright" if abs(roll) < 90 else "upside down"
        header = f"{_cluster_names[cluster_id]} #{cluster_id}   {tag_count}/4 tags   {orientation}   cam pitch {camera_pitch:+.1f}"

        rows = [
            (
                "range",
                format_value(target_range, 1, "in"),
                "bearing",
                format_value(bearing, 2, "deg"),
            ),
            (
                "height",
                format_value(target_height, 1, "in"),
                "elevation",
                format_value(elevation, 2, "deg"),
            ),
            (
                "pitch",
                format_value(sticker_pitch, 1, "deg"),
                "roll",
                format_value(roll, 1, "deg"),
            ),
        ]

    def text_width(text):
        return cv2.getTextSize(
            text,
            font,
            font_scale,
            thickness,
        )[0][0]

    column_positions = [
        0,
        int(128 * image_scale),
        int(142 * image_scale),
        int(312 * image_scale),
    ]

    box_width = (
        max(
            column_positions[-1],
            text_width(header),
        )
        + 2 * padding
    )

    box_height = (len(rows) + 1) * line_height + padding

    left = int(6 * image_scale)
    bottom = image.shape[0] - int(6 * image_scale)
    top = bottom - box_height

    readout_region = image[top:bottom, left : left + box_width]
    readout_region[:] = (readout_region * 0.35).astype(np.uint8)

    cv2.rectangle(
        image,
        (left, top),
        (left + box_width, bottom),
        color,
        1,
    )

    text_x = left + padding
    text_y = top + line_height - int(4 * image_scale)

    cv2.putText(
        image,
        header,
        (text_x, text_y),
        font,
        font_scale,
        color,
        thickness,
        cv2.LINE_AA,
    )

    for row_index, (label_1, value_1, label_2, value_2) in enumerate(rows):
        y = text_y + (row_index + 1) * line_height

        cv2.putText(
            image,
            label_1,
            (text_x + column_positions[0], y),
            font,
            font_scale,
            _label_text_color,
            thickness,
            cv2.LINE_AA,
        )

        cv2.putText(
            image,
            value_1,
            (text_x + column_positions[1] - text_width(value_1), y),
            font,
            font_scale,
            _value_text_color,
            thickness,
            cv2.LINE_AA,
        )

        cv2.putText(
            image,
            label_2,
            (text_x + column_positions[2], y),
            font,
            font_scale,
            _label_text_color,
            thickness,
            cv2.LINE_AA,
        )

        cv2.putText(
            image,
            value_2,
            (text_x + column_positions[3] - text_width(value_2), y),
            font,
            font_scale,
            _value_text_color,
            thickness,
            cv2.LINE_AA,
        )


def project_cluster_pose(
    rotation_vector,
    translation,
    camera_matrix,
    distortion,
    include_overlays=True,
):
    """
    Project the cluster outline, center, and target point into image space,
    and compute image-space roll from the projected +x axis.

    Returns:
        (outline, center_xy, target_xy, roll)
    """
    if not include_overlays:
        axis_points = np.array(
            [
                [0, 0, 0],  # Cluster center
                [1, 0, 0],  # Point along +x, used for roll
            ],
            dtype=np.float32,
        )
        projected_axis = cv2.projectPoints(
            axis_points,
            rotation_vector,
            translation,
            camera_matrix,
            distortion,
        )[0].reshape(-1, 2)

        center_x, center_y = projected_axis[0]
        x_axis_point = projected_axis[1]
        roll = math.degrees(
            math.atan2(
                -(x_axis_point[1] - center_y),
                x_axis_point[0] - center_x,
            )
        )
        return np.array([[]]), None, None, roll

    projection_points = np.array(
        [
            [0, 0, 0],  # Cluster center
            [1, 0, 0],  # Point along +x, used for roll
            _target_offset_from_cluster_center,  # Target point
            [-8.125, -_half_tag_size_in_inches, 0],  # Cluster outline corners
            [8.125, -_half_tag_size_in_inches, 0],
            [8.125, _half_tag_size_in_inches, 0],
            [-8.125, _half_tag_size_in_inches, 0],
        ],
        dtype=np.float32,
    )

    projected_points = cv2.projectPoints(
        projection_points,
        rotation_vector,
        translation,
        camera_matrix,
        distortion,
    )[0].reshape(-1, 2)

    center_x, center_y = projected_points[0]
    x_axis_point = projected_points[1]
    roll = math.degrees(
        math.atan2(
            -(x_axis_point[1] - center_y),
            x_axis_point[0] - center_x,
        )
    )

    outline = projected_points[3:].astype(np.int32).reshape(-1, 1, 2)
    center_xy = (int(center_x), int(center_y))
    target_xy = (int(projected_points[2, 0]), int(projected_points[2, 1]))

    return outline, center_xy, target_xy, roll


def draw_cluster_pose(image, outline, center_xy, target_xy):
    """Draw the estimated cluster outline, cluster center, and target point."""
    cv2.polylines(
        image,
        [outline],
        True,
        (255, 0, 255),
        1,
    )

    cv2.circle(
        image,
        center_xy,
        4,
        (255, 0, 255),
        1,
    )

    cv2.drawMarker(
        image,
        target_xy,
        (255, 0, 255),
        cv2.MARKER_CROSS,
        30,
        2,
    )


# ---------------------------------------------------------------------------
# Limelight pipeline entry points
# ---------------------------------------------------------------------------


def runPipeline(image, llrobot):
    """
    Limelight entry point.

    When the camera is mounted upside down, rotate the image upright for
    detection and drawing, then rotate the processed image and contour back
    to the sensor's original orientation.
    """
    if not _camera_mounted_upside_down:
        return process(image, llrobot)

    contour, processed_image, output = process(
        cv2.rotate(image, cv2.ROTATE_180),
        llrobot,
    )

    image_height, image_width = image.shape[:2]

    if contour.size:
        contour = np.array([image_width - 1, image_height - 1], np.int32) - contour

    return (
        contour,
        cv2.rotate(processed_image, cv2.ROTATE_180),
        output,
    )


def process(image, llrobot):
    """Process one camera frame and return the selected cluster estimate."""
    gray_image = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

    alliance, tracked_clusters, camera_pitch, should_draw_outputs = get_runtime_settings(llrobot)

    clusters = detect_clusters(
        gray_image,
        image,
        tracked_clusters,
        draw_overlays=should_draw_outputs,
    )

    if not clusters:
        if should_draw_outputs:
            draw_readout(image, alliance, camera_pitch, _no_target_output)
        return np.array([[]]), image, _no_target_output

    target_cluster_id = select_closest_cluster(clusters)
    object_corners, image_corners = clusters[target_cluster_id]

    intrinsic_matrix, distortion = camera_model(
        gray_image.shape[1],
        gray_image.shape[0],
    )

    success, rotation_vector, translation = estimate_cluster_pose(
        object_corners,
        image_corners,
        intrinsic_matrix,
        distortion,
    )

    if not success:
        if should_draw_outputs:
            draw_readout(image, alliance, camera_pitch, _no_target_output)
        return np.array([[]]), image, _no_target_output

    translation = translation.ravel()
    rotation_matrix, _ = cv2.Rodrigues(rotation_vector)

    target_point = calculate_target_point(
        rotation_matrix,
        translation,
    )

    target_range, bearing, height, elevation = calculate_target_measurements(
        target_point,
        camera_pitch,
    )

    sticker_pitch = calculate_sticker_pitch(
        rotation_matrix,
        camera_pitch,
    )

    outline, center_xy, target_xy, roll = project_cluster_pose(
        rotation_vector,
        translation,
        intrinsic_matrix,
        distortion,
        include_overlays=should_draw_outputs,
    )

    if should_draw_outputs:
        draw_cluster_pose(image, outline, center_xy, target_xy)

    output = [
        target_cluster_id,
        len(object_corners),
        target_range,
        bearing,
        height,
        elevation,
        sticker_pitch,
        roll,
    ]

    if should_draw_outputs:
        draw_readout(image, alliance, camera_pitch, output)

    return outline, image, output
