import json


def validate_calibration(calibration, axis_map, axis_sign):
    profile = calibration["profile"]
    if calibration["mode"] != 0x08:
        raise ValueError("Calibration must use IMUPLUS mode")
    if calibration["axis_map"] != axis_map or calibration["axis_sign"] != axis_sign:
        raise ValueError("Calibration does not match the IMU mounting")
    if len(profile) != 22:
        raise ValueError("IMU profile must contain 22 bytes")
    for value in profile:
        if not isinstance(value, int) or not 0 <= value <= 255:
            raise ValueError("IMU profile contains an invalid byte")
    return calibration


def save_calibration(filename, calibration, axis_map, axis_sign):
    # Validate before opening the destination, then write the JSON file.
    validate_calibration(calibration, axis_map, axis_sign)
    with open(filename, "w") as file:
        json.dump(calibration, file)


def load_calibration(filename, axis_map, axis_sign):
    # Read and validate; startup code reports errors or repeats calibration.
    with open(filename, "r") as file:
        calibration = json.load(file)
    validate_calibration(calibration, axis_map, axis_sign)
    return calibration