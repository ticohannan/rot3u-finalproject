import cv2
import numpy as np
import json
import os
import json
from pathlib import Path
from pupil_apriltags import Detector


DEFAULT_RED_RANGES = [
    ((0, 100, 60), (10, 255, 255)),
    ((170, 100, 60), (179, 255, 255)),
]

DEFAULT_BLUE_RANGES = [
    ((95, 80, 50), (135, 255, 255)),
]


# ============================================================
# IMAGE LOADING
# ============================================================


def load_image(path):
    image = cv2.imread(path)

    if image is None:
        raise FileNotFoundError(f"Could not load image: {path}")

    return image


# ============================================================
# APRILTAG DETECTION
# ============================================================


def detect_tags(image, tag_positions):
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

    detector = Detector(
        families="tag36h11",
        nthreads=2,
        quad_decimate=1.0,
        quad_sigma=0.0,
        refine_edges=1,
        decode_sharpening=0.25,
    )

    raw_detections = detector.detect(gray)

    detected_tags = {}

    for detection in raw_detections:
        tag_id = detection.tag_id

        # Ignore tags that are not part of our board.
        if tag_id not in tag_positions:
            continue

        if tag_id in detected_tags:
            raise ValueError(f"Duplicate AprilTag ID: {tag_id}")

        center = np.array(detection.center, dtype=np.float32)
        corners = np.array(detection.corners, dtype=np.float32)
        detected_tags[tag_id] = {"center": center, "corners": corners}

        print(f"Detected tag {tag_id} " f"({tag_positions[tag_id]}) " f"at {center}")

    missing = set(tag_positions.keys()) - set(detected_tags.keys())

    if missing:
        raise ValueError(f"Missing AprilTags: {missing}")

    return detected_tags


# ============================================================
# APRILTAG VISUALIZATION
# ============================================================


def draw_detected_tags(image, detections):
    result = image.copy()

    for tag_id, data in detections.items():
        center = tuple(np.round(data["center"]).astype(int))
        corners = np.round(data["corners"]).astype(int)
        cv2.polylines(result, [corners], True, (0, 255, 0), 3)
        cv2.circle(result, center, 6, (0, 0, 255), -1)
        cv2.putText(
            result, str(tag_id), center, cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 0, 0), 2
        )

    return result


# ============================================================
# PERSPECTIVE TRANSFORMATION
# ============================================================


def warp_board(image, detections, board_size):
    # Your physical tag layout:
    #
    #     1 ---------------- 0
    #     |                  |
    #     |                  |
    #     |                  |
    #     3 ---------------- 2
    #
    # OpenCV needs the points in:
    # top-left, top-right, bottom-right, bottom-left

    source_points = np.array(
        [
            detections[1]["center"],
            detections[0]["center"],
            detections[2]["center"],
            detections[3]["center"],
        ],
        dtype=np.float32,
    )

    destination_points = np.array(
        [
            [0, 0],
            [board_size - 1, 0],
            [board_size - 1, board_size - 1],
            [0, board_size - 1],
        ],
        dtype=np.float32,
    )

    homography = cv2.getPerspectiveTransform(source_points, destination_points)

    warped = cv2.warpPerspective(image, homography, (board_size, board_size))

    return warped, homography


# ============================================================
# GRID CONSTRUCTION
# ============================================================


def construct_grid(board_size, grid_size, margin_fraction, offset_x=0, offset_y=0):
    margin = board_size * margin_fraction

    # The offsets move the ENTIRE grid.
    #
    # Negative X = left
    # Positive X = right
    # Negative Y = up
    # Positive Y = down

    grid_start_x = margin + offset_x
    grid_end_x = board_size - margin + offset_x

    grid_start_y = margin + offset_y
    grid_end_y = board_size - margin + offset_y

    grid_width = grid_end_x - grid_start_x
    grid_height = grid_end_y - grid_start_y

    square_width = grid_width / grid_size
    square_height = grid_height / grid_size

    square_centers = []

    playable_matrix = np.zeros((grid_size, grid_size), dtype=np.int8)

    for row in range(grid_size):

        row_centers = []

        for col in range(grid_size):

            x1 = grid_start_x + col * square_width

            y1 = grid_start_y + row * square_height

            x2 = x1 + square_width
            y2 = y1 + square_height

            center_x = (x1 + x2) / 2

            center_y = (y1 + y2) / 2

            row_centers.append([center_x, center_y])

            # Standard checkers pattern:
            # every other square is playable.
            if (row + col) % 2 == 1:
                playable_matrix[row, col] = 1

        square_centers.append(row_centers)

    return {
        "square_centers": square_centers,
        "playable_matrix": playable_matrix,
        "grid_start_x": grid_start_x,
        "grid_end_x": grid_end_x,
        "grid_start_y": grid_start_y,
        "grid_end_y": grid_end_y,
        "square_width": square_width,
        "square_height": square_height,
    }


# ============================================================
# GRID VISUALIZATION
# ============================================================


def draw_grid(image, grid_data, grid_size):
    result = image.copy()
    start_x = int(round(grid_data["grid_start_x"]))
    end_x = int(round(grid_data["grid_end_x"]))
    start_y = int(round(grid_data["grid_start_y"]))
    end_y = int(round(grid_data["grid_end_y"]))
    square_width = grid_data["square_width"]
    square_height = grid_data["square_height"]
    square_centers = grid_data["square_centers"]

    # Draw the outer boundary.
    cv2.rectangle(result, (start_x, start_y), (end_x, end_y), (0, 255, 0), 3)

    # Draw the grid.
    for i in range(grid_size + 1):
        x = int(round(grid_data["grid_start_x"] + i * square_width))
        y = int(round(grid_data["grid_start_y"] + i * square_height))
        cv2.line(result, (x, start_y), (x, end_y), (0, 255, 0), 2)
        cv2.line(result, (start_x, y), (end_x, y), (0, 255, 0), 2)

    # Draw centers and coordinates.

    for row in range(grid_size):
        for col in range(grid_size):
            x, y = square_centers[row][col]

            x = int(round(x))
            y = int(round(y))

            cv2.circle(result, (x, y), 4, (0, 0, 255), -1)

            cv2.putText(
                result,
                f"{row},{col}",
                (x - 17, y + 20),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.35,
                (255, 0, 0),
                1,
            )

    return result


# ============================================================
# PIECE DETECTION
# ============================================================


def classify_square(
    image,
    row,
    col,
    grid_data,
    red_ranges,
    blue_ranges,
    minimum_piece_fraction,
):
    # Calculate the square boundaries.
    x1 = grid_data["grid_start_x"] + col * grid_data["square_width"]
    y1 = grid_data["grid_start_y"] + row * grid_data["square_height"]

    x2 = x1 + grid_data["square_width"]
    y2 = y1 + grid_data["square_height"]

    # Only examine the center portion of the square.
    # This avoids grid lines and neighboring squares.
    padding_fraction = 0.15

    padding_x = grid_data["square_width"] * padding_fraction
    padding_y = grid_data["square_height"] * padding_fraction

    roi_x1 = int(x1 + padding_x)
    roi_y1 = int(y1 + padding_y)
    roi_x2 = int(x2 - padding_x)
    roi_y2 = int(y2 - padding_y)

    roi = image[roi_y1:roi_y2, roi_x1:roi_x2]

    if roi.size == 0:
        return ".", 0.0, None

    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)

    # Create masks using all calibrated HSV ranges.
    red_mask = create_color_mask(hsv, red_ranges)
    blue_mask = create_color_mask(hsv, blue_ranges)

    # Clean up small isolated pixels.
    kernel = np.ones((3, 3), np.uint8)

    red_mask = cv2.morphologyEx(red_mask, cv2.MORPH_OPEN, kernel)
    blue_mask = cv2.morphologyEx(blue_mask, cv2.MORPH_OPEN, kernel)

    # Calculate what fraction of the ROI looks like each color.
    total_pixels = roi.shape[0] * roi.shape[1]

    red_fraction = np.count_nonzero(red_mask) / total_pixels
    blue_fraction = np.count_nonzero(blue_mask) / total_pixels

    # Return the most likely classification.
    if red_fraction >= minimum_piece_fraction and red_fraction > blue_fraction:
        return "r", red_fraction, (roi_x1, roi_y1, roi_x2, roi_y2)

    if blue_fraction >= minimum_piece_fraction and blue_fraction > red_fraction:
        return "b", blue_fraction, (roi_x1, roi_y1, roi_x2, roi_y2)

    return ".", max(red_fraction, blue_fraction), (roi_x1, roi_y1, roi_x2, roi_y2)

# ============================================================
# DETECT ALL PIECES
# ============================================================

def load_color_calibration(path="output/color_calibration.json"):
    """
    Load red and blue HSV ranges from the calibration JSON file.

    Returns:
        red_ranges, blue_ranges
    """

    calibration_path = Path(path)

    if not calibration_path.exists():
        print(f"Calibration file not found: {calibration_path}")
        print("Using default color values.")
        return DEFAULT_RED_RANGES, DEFAULT_BLUE_RANGES

    try:
        with open(calibration_path, "r") as file:
            calibration_data = json.load(file)

        red_ranges = calibration_data["red"]["ranges"]
        blue_ranges = calibration_data["blue"]["ranges"]

        # Convert JSON lists into tuples so the result has the
        # same format as our original constants.
        red_ranges = [
            (tuple(lower), tuple(upper))
            for lower, upper in red_ranges
        ]

        blue_ranges = [
            (tuple(lower), tuple(upper))
            for lower, upper in blue_ranges
        ]

        # Don't silently accept an empty calibration.
        if not red_ranges or not blue_ranges:
            raise ValueError("Calibration file contains empty color ranges.")

        print(f"Loaded color calibration from: {calibration_path}")

        return red_ranges, blue_ranges

    except (OSError, json.JSONDecodeError, KeyError, ValueError) as error:
        print(f"Could not load color calibration: {error}")
        print("Using default color values.")

        return DEFAULT_RED_RANGES, DEFAULT_BLUE_RANGES

def detect_pieces(
    image,
    grid_data,
    grid_size,
    red_ranges,
    blue_ranges,
    minimum_piece_fraction,
):
    state = [["." for _ in range(grid_size)] for _ in range(grid_size)]
    confidence = [[0.0 for _ in range(grid_size)] for _ in range(grid_size)]

    for row in range(grid_size):
        for col in range(grid_size):
            # Ignore non-playable squares.
            if grid_data["playable_matrix"][row, col] == 0:
                continue

            piece, score, _ = classify_square(
                image,
                row,
                col,
                grid_data,
                red_ranges,
                blue_ranges,
                minimum_piece_fraction,
            )

            state[row][col] = piece
            confidence[row][col] = score

    return state, confidence

def create_color_mask(hsv_image, color_ranges):
    """Create a mask from one or more HSV ranges."""

    mask = np.zeros(hsv_image.shape[:2], dtype=np.uint8)

    for lower, upper in color_ranges:
        lower = np.array(lower, dtype=np.uint8)
        upper = np.array(upper, dtype=np.uint8)

        range_mask = cv2.inRange(hsv_image, lower, upper)
        mask = cv2.bitwise_or(mask, range_mask)

    return mask
# ============================================================
# DRAW PIECE DETECTION RESULTS
# ============================================================


def draw_piece_results(image, state, confidence, grid_data, grid_size):
    result = image.copy()

    for row in range(grid_size):
        for col in range(grid_size):
            piece = state[row][col]

            if piece == ".":
                continue

            x, y = grid_data["square_centers"][row][col]

            x = int(round(x))
            y = int(round(y))

            label = f"{piece}: " f"{confidence[row][col]:.2f}"

            cv2.circle(result, (x, y), 20, (255, 255, 0), 3)
            cv2.putText(
                result,
                label,
                (x - 25, y - 25),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.45,
                (255, 255, 0),
                2,
            )

    return result


# ============================================================
# FEN-LIKE CHECKERS NOTATION
# ============================================================


def board_to_fen(board_state, side_to_move="W"):
    """
    Convert an 8x8 board matrix into standard draughts/checkers
    position notation.

    Matrix symbols:
        "." = empty
        "r" = red regular piece
        "R" = red king
        "b" = blue regular piece
        "B" = blue king

    Output format:
        W:W21,22,K30:B5,K10

    The first W or B indicates whose turn it is.

    The board uses standard 1-32 numbering for the playable
    squares of an 8x8 checkers board.
    """

    white_pieces = []
    black_pieces = []

    square_number = 1

    for row in range(8):
        for col in range(8):
            # Only playable squares have checkers square numbers.
            if (row + col) % 2 != 1:
                continue

            piece = board_state[row][col]
            if piece == "r":
                white_pieces.append(str(square_number))

            elif piece == "R":
                white_pieces.append(f"K{square_number}")

            elif piece == "b":
                black_pieces.append(str(square_number))

            elif piece == "B":
                black_pieces.append(f"K{square_number}")

            square_number += 1

    # Build the position string.
    #
    # The piece colors here assume:
    # red  = White
    # blue = Black
    #
    # You can swap these if your physical pieces correspond
    # differently in the solver.

    white_section = "W" + ",".join(white_pieces)
    black_section = "B" + ",".join(black_pieces)

    return f"{side_to_move.upper()}:" f"{white_section}:" f"{black_section}"


# ============================================================
# SAVE GAME STATE
# ============================================================


def save_game_state(output_dir, board_state, confidence, playable_matrix, square_centers, fen):
    state = {
        "board_size": len(board_state),
        "notation": {
            "empty": ".",
            "red_piece": "r",
            "blue_piece": "b",
            "red_king": "R",
            "blue_king": "B",
        },
        "fen": fen,
        "board_state": board_state,
        "confidence": confidence,
        "playable_squares": playable_matrix.tolist(),
        "square_centers": square_centers,
    }

    path = os.path.join(output_dir, "board_state.json")

    with open(path, "w") as file:
        json.dump(state, file, indent=4)

    print(f"Saved game state to {path}")
