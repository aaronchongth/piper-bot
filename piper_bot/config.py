"""Where things are: this arm's devices, and the files in this repository."""
import pathlib

ARM_ID = "velma_arm"
PORT = "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5AA9017258-if00"
CAMERA = "/dev/v4l/by-id/usb-Innomaker_Innomaker-U20CAM-720P_SN0001-video-index0"

ROOT = pathlib.Path(__file__).resolve().parent.parent
ASSETS = ROOT / "assets"
CALIBRATION = ASSETS / "calibration"     # used instead of LeRobot's cache
MJCF = ASSETS / "so101/so101_new_calib.xml"
PARTS = ASSETS / "parts"
POSES = ASSETS / "poses.json"
OUT = ROOT / "outputs"
OUT.mkdir(exist_ok=True)


def connect():
    """The motor bus, opened. Reads only; LeRobot's own connect() would offer to recalibrate."""
    from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig
    bus = SO101Follower(SO101FollowerConfig(id=ARM_ID, port=PORT, use_degrees=True, calibration_dir=CALIBRATION)).bus
    bus.connect()
    return bus
