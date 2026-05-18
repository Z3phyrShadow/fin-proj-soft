from picamera2 import Picamera2


class OrcasCamera:
    """
    Encapsulates all Pi Camera Module 3 access via picamera2/libcamera.

    Pi Camera Module 3 is NOT a V4L2 device — cv2.VideoCapture(0) will NOT
    work. This class must be used for all frame capture in the ORCAS system.

    Usage:
        camera = OrcasCamera(resolution=(640, 480))
        camera.start()
        frame = camera.capture()   # returns RGB888 ndarray usable by YOLO
        camera.stop()
    """

    def __init__(self, resolution=(640, 480)):
        """
        Initialise and configure the camera. Does NOT start streaming yet.
        Call start() separately to allow a settle delay before first capture.

        Args:
            resolution: (width, height) tuple. Default 640x480.
        """
        self.picam2 = Picamera2()
        config = self.picam2.create_preview_configuration(
            main={"size": resolution, "format": "RGB888"}
        )
        self.picam2.configure(config)
        print(f"OrcasCamera: configured at {resolution[0]}x{resolution[1]} RGB888")

    def start(self):
        """Start the camera streaming pipeline."""
        self.picam2.start()
        print("OrcasCamera: streaming started")

    def capture(self):
        """
        Capture and return the current frame as a numpy ndarray (RGB888).
        Directly usable by YOLO and OpenCV without any conversion.
        """
        return self.picam2.capture_array()

    def stop(self):
        """Stop the camera streaming pipeline and release resources."""
        self.picam2.stop()
        print("OrcasCamera: streaming stopped")