import cv2
import os, sys

from utils import (
    load_image,
    detect_tags,
    draw_detected_tags,
    warp_board,
    construct_grid,
    draw_grid,
    detect_pieces,
    draw_piece_results,
    board_to_fen,
    save_game_state,
    load_color_calibration
)


# ============================================================
# CONFIGURATION
# ============================================================
if len(sys.argv) == 2:
    IMAGE_PATH = sys.argv[1]
else:
    IMAGE_PATH = "images/board_test.jpg"
OUTPUT_DIR = "output"

BOARD_SIZE = 800
GRID_SIZE = 8


# ------------------------------------------------------------
# Physical board measurements
# ------------------------------------------------------------

CHECKERBOARD_SIZE_CM = 20.32  # 8 inches
TAG_OFFSET_CM = 4.0


GRID_MARGIN_FRACTION = TAG_OFFSET_CM / (CHECKERBOARD_SIZE_CM + 2 * TAG_OFFSET_CM)


# ------------------------------------------------------------
# Grid fine-tuning
#
# Negative X = move left
# Positive X = move right
#
# Negative Y = move up
# Positive Y = move down
#
# Start at 0, 0 and adjust these based on your visualization.
# ------------------------------------------------------------

GRID_OFFSET_X = -6
GRID_OFFSET_Y = 8


# ------------------------------------------------------------
# AprilTag physical positions
# ------------------------------------------------------------

TAG_POSITIONS = {0: "top-right", 1: "top-left", 2: "bottom-right", 3: "bottom-left"}


# How much of the center of a square must match a piece color
# before we consider that square occupied.

MINIMUM_PIECE_FRACTION = 0.05


# ============================================================
# MAIN
# ============================================================


def main():
    red_ranges, blue_ranges = load_color_calibration()
    
    os.makedirs(OUTPUT_DIR, exist_ok=True)

    # --------------------------------------------------------
    # 1. Load image
    # --------------------------------------------------------

    image = load_image(IMAGE_PATH)
    print(f"Loaded image: {IMAGE_PATH}")
    print(f"Image dimensions: " f"{image.shape[1]} x " f"{image.shape[0]}")

    # --------------------------------------------------------
    # 2. Detect AprilTags
    # --------------------------------------------------------

    detections = detect_tags(image, TAG_POSITIONS)
    tag_visualization = draw_detected_tags(image, detections)
    cv2.imwrite(os.path.join(OUTPUT_DIR, "detected_tags.jpg"), tag_visualization)

    # --------------------------------------------------------
    # 3. Perspective correction
    # --------------------------------------------------------

    warped, homography = warp_board(image, detections, BOARD_SIZE)
    cv2.imwrite(os.path.join(OUTPUT_DIR, "warped_board_raw.jpg"), warped)

    # --------------------------------------------------------
    # 4. Construct grid
    # --------------------------------------------------------

    grid_data = construct_grid(
        board_size=BOARD_SIZE,
        grid_size=GRID_SIZE,
        margin_fraction=GRID_MARGIN_FRACTION,
        offset_x=GRID_OFFSET_X,
        offset_y=GRID_OFFSET_Y,
    )

    grid_visualization = draw_grid(warped, grid_data, GRID_SIZE)
    cv2.imwrite(os.path.join(OUTPUT_DIR, "warped_board_grid.jpg"), grid_visualization)

    # --------------------------------------------------------
    # 5. Detect pieces
    #
    # IMPORTANT:
    # Use the clean warped image here, not the image with
    # the green grid drawn on it.
    # --------------------------------------------------------

    board_state, confidence = detect_pieces(
        warped, grid_data, GRID_SIZE, red_ranges, blue_ranges, MINIMUM_PIECE_FRACTION
    )

    # --------------------------------------------------------
    # 6. Create visualization of detected pieces
    # --------------------------------------------------------

    piece_visualization = draw_piece_results(
        grid_visualization, board_state, confidence, grid_data, GRID_SIZE
    )
    cv2.imwrite(os.path.join(OUTPUT_DIR, "piece_detection.jpg"), piece_visualization)

    # --------------------------------------------------------
    # 7. Convert board state to FEN-like notation
    # --------------------------------------------------------

    fen = board_to_fen(board_state, side_to_move="w")

    # --------------------------------------------------------
    # 8. Save results
    # --------------------------------------------------------

    save_game_state(
        OUTPUT_DIR,
        board_state,
        confidence,
        grid_data["playable_matrix"],
        grid_data["square_centers"],
        fen,
    )

    # --------------------------------------------------------
    # Print results
    # --------------------------------------------------------

    print("\nBoard state:")

    for row in board_state:
        print(row)

    print("\nFEN:")
    print(fen)

    print("\nGrid calibration:")
    print(f"Margin fraction: " f"{GRID_MARGIN_FRACTION:.4f}")

    print(f"Grid X offset: " f"{GRID_OFFSET_X}")

    print(f"Grid Y offset: " f"{GRID_OFFSET_Y}")

    print("\nFinished!")


if __name__ == "__main__":
    main()
