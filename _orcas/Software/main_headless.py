import time
import webbrowser
import orcas_serial
from orcas_camera import OrcasCamera
from tracking_controller import TrackingController
import web_server

def main():
    print("Starting ORCAS Autonomous Tracker...")

    # Start the web dashboard in a background thread
    print("Starting Web Server...")
    web_server.start_background_server()
    
    # Automatically open the dashboard in the default browser
    try:
        webbrowser.open("http://127.0.0.1:5000")
    except Exception as e:
        print(f"Could not open browser automatically: {e}")

    # ── STM32 UART init ────────────────────────────────────────────────────────
    # The Nucleo resets when the serial port is opened (DTR toggles). Wait long
    # enough for it to boot and finish the pan homing sequence before sending
    # any commands. 3 seconds is conservative; reduce to 2 s once confirmed.
    print("Waiting for STM32 to boot and home...")
    time.sleep(3)
    if orcas_serial.init() != 0:
        print("WARNING: STM32 UART init failed. Motors will not respond.")
        print("  - Check USB cable (Nucleo micro-USB → Pi USB-A)")
        print("  - Verify firmware is flashed on the Nucleo")
        print("  - Run: ls /dev/ttyACM* to confirm device exists")

    # ── Camera init (Pi Camera Module 3 via picamera2/libcamera) ──────────────
    # Pi Camera Module 3 is NOT a V4L2 device — cv2.VideoCapture(0) will NOT
    # work. It must be accessed through picamera2 / libcamera.
    print("Initialising Pi Camera Module 3...")
    camera = None
    tracker = None
    try:
        camera = OrcasCamera(resolution=(640, 480))
        camera.start()
        time.sleep(1)   # allow auto-exposure to settle
        print("Camera ready.")

        tracker = TrackingController()

        print("Entering Main Loop. Press Ctrl+C to stop.")
        prev_time = time.time()   # used to compute real dt each iteration
        while True:
            now = time.time()
            dt = now - prev_time
            prev_time = now

            # capture_array() returns an ndarray (RGB888) directly usable by YOLO
            frame = camera.capture()
            if frame is None or frame.size == 0:
                print("Failed to grab frame from camera. Retrying...")
                time.sleep(0.5)
                continue

            # Run the autonomous state machine, passing real elapsed time
            tracker.update(frame, dt)
            tracker.laser.tick()
            
            # Fetch distance for telemetry
            ret, dist = orcas_serial.get_aiming_distance()
            distance_mm = dist if ret == 0 else 0
            
            # Update web server state with the latest info
            web_server.update_state(frame, tracker, distance_mm)

    except KeyboardInterrupt:
        print("\nKeyboardInterrupt received. Stopping ORCAS...")

    except Exception as e:
        print(f"Runtime error: {e}")
        import traceback; traceback.print_exc()

    finally:
        if camera is not None:
            camera.stop()
        orcas_serial.kill()
        if tracker is not None:
            tracker.laser.cleanup()
        print("Cleanup complete. Exiting.")

if __name__ == "__main__":
    main()