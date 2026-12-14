import cv2
import numpy as np
import json
import os
import sys

# ============================================================
# CONFIGURATION
# ============================================================

DEFAULT_IMAGE_PATH = "images/board_test.jpg"
OUTPUT_FILE = "output/color_calibration.json"

WINDOW_NAME = "Color Calibration"

DEFAULT_RADIUS = 30
MAX_RADIUS = 150

HUE_TOLERANCE = 10
SATURATION_TOLERANCE = 60
VALUE_TOLERANCE = 60

# Maximum initial window dimensions as a fraction of the
# available screen resolution.
SCREEN_WIDTH_FRACTION = 0.90
SCREEN_HEIGHT_FRACTION = 0.85


# ============================================================
# APPLICATION STATE
# ============================================================

image = None
display_image = None

current_mode = "red"

red_samples = []
blue_samples = []

mouse_x = 0
mouse_y = 0

# Transformation between the original image and displayed image.
display_scale = 1.0
display_offset_x = 0
display_offset_y = 0

window_closed = False


# ============================================================
# COLOR SAMPLING
# ============================================================


def clamp(value, minimum, maximum):
    return max(minimum, min(maximum, value))

def circular_mean_hue(hues):
    """Calculate a mean hue while accounting for the circular HSV scale."""

    angles = np.array(hues, dtype=np.float32) * (2.0 * np.pi / 180.0)

    sin_mean = np.mean(np.sin(angles))
    cos_mean = np.mean(np.cos(angles))

    angle = np.arctan2(sin_mean, cos_mean)

    if angle < 0:
        angle += 2.0 * np.pi

    return (angle * 180.0 / (2.0 * np.pi)) % 180.0

def get_average_hsv(image, x, y, radius):
    """Calculate the average color inside a circular region."""

    height, width = image.shape[:2]

    x1 = max(0, x - radius)
    y1 = max(0, y - radius)
    x2 = min(width, x + radius + 1)
    y2 = min(height, y + radius + 1)

    roi = image[y1:y2, x1:x2]

    if roi.size == 0:
        return None

    mask = np.zeros(roi.shape[:2], dtype=np.uint8)

    center_x = x - x1
    center_y = y - y1

    cv2.circle(mask, (center_x, center_y), radius, 255, -1)

    # Average the original BGR colors first.
    average_bgr = cv2.mean(roi, mask=mask)[:3]

    # Convert the single averaged BGR color to HSV.
    average_pixel = np.array(
        [[[int(average_bgr[0]), int(average_bgr[1]), int(average_bgr[2])]]],
        dtype=np.uint8,
    )

    average_hsv = cv2.cvtColor(
        average_pixel,
        cv2.COLOR_BGR2HSV,
    )

    return average_hsv[0, 0].astype(np.float32)

def hsv_to_bgr(hsv):
    """Convert an HSV value into a BGR color for display."""

    pixel = np.array([[[int(hsv[0]), int(hsv[1]), int(hsv[2])]]], dtype=np.uint8)

    converted = cv2.cvtColor(pixel, cv2.COLOR_HSV2BGR)

    return tuple(int(value) for value in converted[0, 0])


def get_average_sample(samples):
    """Calculate average HSV, using a circular mean for hue."""

    if not samples:
        return None

    samples = np.array(samples, dtype=np.float32)

    average_hue = circular_mean_hue(samples[:, 0])
    average_saturation = np.mean(samples[:, 1])
    average_value = np.mean(samples[:, 2])

    return np.array([
        average_hue,
        average_saturation,
        average_value,
    ], dtype=np.float32)


# ============================================================
# HSV RANGE CREATION
# ============================================================


def get_hsv_ranges(samples, hue_tolerance=10, saturation_tolerance=60, value_tolerance=60):
    """Generate HSV ranges, correctly handling red's hue wraparound."""

    samples = np.array(samples, dtype=np.float32)

    hues = samples[:, 0]
    saturations = samples[:, 1]
    values = samples[:, 2]

    # Calculate saturation and value bounds normally.
    lower_s = max(0, int(np.min(saturations) - saturation_tolerance))
    upper_s = min(255, int(np.max(saturations) + saturation_tolerance))

    lower_v = max(0, int(np.min(values) - value_tolerance))
    upper_v = min(255, int(np.max(values) + value_tolerance))

    # Red samples can appear near both 0 and 179.
    wraps_around = np.any(hues < 20) and np.any(hues > 160)

    if wraps_around:
        low_hues = hues[hues < 20]
        high_hues = hues[hues > 160]

        low_upper = min(179, int(np.max(low_hues) + hue_tolerance))
        high_lower = max(0, int(np.min(high_hues) - hue_tolerance))

        return [
            (
                [0, lower_s, lower_v],
                [low_upper, upper_s, upper_v],
            ),
            (
                [high_lower, lower_s, lower_v],
                [179, upper_s, upper_v],
            ),
        ]

    lower_h = max(0, int(np.min(hues) - hue_tolerance))
    upper_h = min(179, int(np.max(hues) + hue_tolerance))

    return [
        (
            [lower_h, lower_s, lower_v],
            [upper_h, upper_s, upper_v],
        )
    ]

# ============================================================
# DISPLAY TRANSFORMATION
# ============================================================


def get_display_size():
    """
    Get the available image area inside the OpenCV window.

    The returned dimensions are used to create a letterboxed
    image, preserving the original image aspect ratio.
    """

    try:
        _, _, width, height = cv2.getWindowImageRect(WINDOW_NAME)

        if width > 0 and height > 0:
            return width, height

    except cv2.error:
        pass

    return image.shape[1], image.shape[0]


def create_display_image():
    """
    Scale the original image proportionally to fit the window.

    Any unused space is filled with a dark background.
    """

    global display_scale
    global display_offset_x
    global display_offset_y

    original_height, original_width = image.shape[:2]
    canvas_width, canvas_height = get_display_size()

    display_scale = min(canvas_width / original_width, canvas_height / original_height)

    scaled_width = max(1, int(original_width * display_scale))
    scaled_height = max(1, int(original_height * display_scale))

    display_offset_x = (canvas_width - scaled_width) // 2
    display_offset_y = (canvas_height - scaled_height) // 2

    resized = cv2.resize(
        image,
        (scaled_width, scaled_height),
        interpolation=cv2.INTER_AREA if display_scale < 1 else cv2.INTER_LINEAR,
    )

    canvas = np.full((canvas_height, canvas_width, 3), (35, 35, 35), dtype=np.uint8)

    canvas[
        display_offset_y : display_offset_y + scaled_height,
        display_offset_x : display_offset_x + scaled_width,
    ] = resized

    return canvas


def original_to_display(x, y):
    """Convert original image coordinates to window coordinates."""

    display_x = int(x * display_scale + display_offset_x)
    display_y = int(y * display_scale + display_offset_y)

    return display_x, display_y


def display_to_original(x, y):
    """Convert window coordinates to original image coordinates."""

    original_x = int((x - display_offset_x) / display_scale)
    original_y = int((y - display_offset_y) / display_scale)

    height, width = image.shape[:2]

    original_x = clamp(original_x, 0, width - 1)
    original_y = clamp(original_y, 0, height - 1)

    return original_x, original_y


# ============================================================
# USER INTERFACE
# ============================================================


def draw_ui():
    """Draw the sampling circle, color preview, and instructions."""

    global display_image

    result = create_display_image()

    radius = max(1, cv2.getTrackbarPos("Sample Radius", WINDOW_NAME))

    current_hsv = get_average_hsv(image, mouse_x, mouse_y, radius)

    # Draw the sampling circle in display coordinates.
    circle_x, circle_y = original_to_display(mouse_x, mouse_y)
    display_radius = max(1, int(radius * display_scale))

    cv2.circle(result, (circle_x, circle_y), display_radius, (0, 255, 255), 2)

    # Information panel uses fixed screen-pixel dimensions.
    panel_width = 440
    panel_height = 195

    cv2.rectangle(result, (10, 10), (panel_width, panel_height), (30, 30, 30), -1)

    cv2.rectangle(result, (10, 10), (panel_width, panel_height), (180, 180, 180), 1)

    # Current average color swatch.
    swatch_x = 25
    swatch_y = 25
    swatch_size = 85

    swatch_color = hsv_to_bgr(current_hsv) if current_hsv is not None else (0, 0, 0)

    cv2.rectangle(
        result,
        (swatch_x, swatch_y),
        (swatch_x + swatch_size, swatch_y + swatch_size),
        swatch_color,
        -1,
    )

    cv2.rectangle(
        result,
        (swatch_x, swatch_y),
        (swatch_x + swatch_size, swatch_y + swatch_size),
        (255, 255, 255),
        2,
    )

    text_x = 130

    cv2.putText(
        result,
        f"Sampling: {current_mode.upper()}",
        (text_x, 42),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.75,
        (255, 255, 255),
        2,
    )

    if current_hsv is not None:
        hsv_text = (
            f"HSV: {current_hsv[0]:.0f}, "
            f"{current_hsv[1]:.0f}, "
            f"{current_hsv[2]:.0f}"
        )
    else:
        hsv_text = "HSV: unavailable"

    cv2.putText(
        result,
        hsv_text,
        (text_x, 75),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.65,
        (220, 220, 220),
        1,
    )

    cv2.putText(
        result,
        f"Radius: {radius}px",
        (text_x, 105),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.65,
        (220, 220, 220),
        1,
    )

    instructions = [
        "Click: add sample     R: red     B: blue",
        "C: clear samples      S: save",
        "Q / Esc: quit",
    ]

    text_y = 135

    for instruction in instructions:
        cv2.putText(
            result,
            instruction,
            (25, text_y),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (230, 230, 230),
            1,
        )
        text_y += 20

    cv2.putText(
        result,
        f"Red: {len(red_samples)} samples    Blue: {len(blue_samples)} samples",
        (25, 185),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.5,
        (190, 190, 190),
        1,
    )

    display_image = result


def mouse_callback(event, x, y, flags, param):
    """Track the mouse and sample colors when clicked."""

    global mouse_x, mouse_y

    if event == cv2.EVENT_MOUSEMOVE or event == cv2.EVENT_LBUTTONDOWN:
        # Convert from displayed coordinates to original image coordinates.
        original_x, original_y = display_to_original(x, y)

        mouse_x = original_x
        mouse_y = original_y

    if event == cv2.EVENT_LBUTTONDOWN:
        radius = max(1, cv2.getTrackbarPos("Sample Radius", WINDOW_NAME))

        average_hsv = get_average_hsv(image, mouse_x, mouse_y, radius)

        if average_hsv is None:
            return

        if current_mode == "red":
            red_samples.append(average_hsv)
        else:
            blue_samples.append(average_hsv)

        print(
            f"Added {current_mode} sample at "
            f"({mouse_x}, {mouse_y}): "
            f"HSV = {average_hsv.round(1)}"
        )

    draw_ui()


def on_radius_changed(value):
    """Redraw the interface when the radius slider changes."""

    draw_ui()


# ============================================================
# SAVE CALIBRATION
# ============================================================


def save_calibration():
    red_average = get_average_sample(red_samples)
    blue_average = get_average_sample(blue_samples)

    calibration = {
        "red": {
            "sample_count": len(red_samples),
            "average_hsv": red_average.tolist() if red_average is not None else None,
            "ranges": get_hsv_ranges(red_samples) if red_samples else [],
        },
        "blue": {
            "sample_count": len(blue_samples),
            "average_hsv": blue_average.tolist() if blue_average is not None else None,
            "ranges": get_hsv_ranges(blue_samples) if blue_samples else [],
        },
    }

    output_directory = os.path.dirname(OUTPUT_FILE)

    if output_directory:
        os.makedirs(output_directory, exist_ok=True)

    with open(OUTPUT_FILE, "w") as file:
        json.dump(calibration, file, indent=4)

    print(f"\nCalibration saved to: {OUTPUT_FILE}")
    print(f"Red average HSV:  {red_average}")
    print(f"Red ranges:       {calibration['red']['ranges']}")
    print(f"Blue average HSV: {blue_average}")
    print(f"Blue ranges:      {calibration['blue']['ranges']}")

# ============================================================
# MAIN
# ============================================================


def main():
    global image
    global mouse_x
    global mouse_y
    global current_mode
    global window_closed

    image_path = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_IMAGE_PATH

    image = cv2.imread(image_path)

    if image is None:
        raise FileNotFoundError(f"Could not load image: {image_path}")

    height, width = image.shape[:2]

    mouse_x = width // 2
    mouse_y = height // 2

    print(f"Loaded image: {image_path}")
    print(f"Image size: {width} x {height}")
    print("\nControls:")
    print("  Move mouse     Preview color and sampling area")
    print("  Click          Add a sample")
    print("  R              Switch to red")
    print("  B              Switch to blue")
    print("  C              Clear samples")
    print("  S              Save calibration")
    print("  Q / Escape     Quit")

    # Get monitor dimensions on Windows.
    try:
        import ctypes

        user32 = ctypes.windll.user32
        screen_width = user32.GetSystemMetrics(0)
        screen_height = user32.GetSystemMetrics(1)

    except (AttributeError, OSError):
        screen_width, screen_height = 1920, 1080

    max_width = int(screen_width * SCREEN_WIDTH_FRACTION)
    max_height = int(screen_height * SCREEN_HEIGHT_FRACTION)

    # Calculate the initial window size while preserving
    # the original image aspect ratio.
    initial_scale = min(max_width / width, max_height / height, 1.0)

    initial_width = max(1, int(width * initial_scale))
    initial_height = max(1, int(height * initial_scale))

    # Create a normal, resizable window.
    cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_NORMAL)

    cv2.resizeWindow(WINDOW_NAME, initial_width, initial_height)

    cv2.createTrackbar(
        "Sample Radius", WINDOW_NAME, DEFAULT_RADIUS, MAX_RADIUS, on_radius_changed
    )

    cv2.setMouseCallback(WINDOW_NAME, mouse_callback)

    # Initial display.
    draw_ui()
    cv2.imshow(WINDOW_NAME, display_image)

    while True:
        key = cv2.waitKey(20) & 0xFF

        # Check for a user closing the window with its X button.
        try:
            if cv2.getWindowProperty(WINDOW_NAME, cv2.WND_PROP_VISIBLE) < 1:
                break
        except cv2.error:
            break

        if key == ord("r"):
            current_mode = "red"
            print("Switched to RED sampling.")
            draw_ui()

        elif key == ord("b"):
            current_mode = "blue"
            print("Switched to BLUE sampling.")
            draw_ui()

        elif key == ord("c"):
            red_samples.clear()
            blue_samples.clear()
            print("Cleared all samples.")
            draw_ui()

        elif key == ord("s"):
            save_calibration()

        elif key == ord("q") or key == 27:
            break

        # Redraw using the current window dimensions.
        try:
            cv2.imshow(WINDOW_NAME, display_image)
        except cv2.error:
            break

    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
