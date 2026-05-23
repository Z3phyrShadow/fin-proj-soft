import threading
import time
import cv2
import logging
from flask import Flask, render_template, Response, jsonify

app = Flask(__name__)

# Suppress Flask default logging to avoid cluttering the terminal
log = logging.getLogger('werkzeug')
log.setLevel(logging.ERROR)

class SharedState:
    def __init__(self):
        self.lock = threading.Lock()
        self.latest_frame = None
        self.tracker = None
        self.distance = 0

shared_state = SharedState()

def generate_video_feed():
    """Generator function that yields JPEG encoded frames for MJPEG streaming."""
    while True:
        with shared_state.lock:
            frame = shared_state.latest_frame
        
        if frame is None:
            time.sleep(0.05)
            continue
            
        # frame is RGB888, cv2 expects BGR for JPEG encoding
        # BUT picamera2 capture_array is often RGB. Let's convert to BGR.
        bgr_frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
        
        # Encode as JPEG
        ret, jpeg = cv2.imencode('.jpg', bgr_frame)
        if not ret:
            time.sleep(0.05)
            continue
            
        yield (b'--frame\r\n'
               b'Content-Type: image/jpeg\r\n\r\n' + jpeg.tobytes() + b'\r\n\r\n')
        
        # Small sleep to yield execution and prevent 100% thread CPU
        time.sleep(0.03)

@app.route('/')
def index():
    return render_template('index.html')

@app.route('/video_feed')
def video_feed():
    return Response(generate_video_feed(),
                    mimetype='multipart/x-mixed-replace; boundary=frame')

@app.route('/api/status')
def status():
    """Returns the current state of the system for the dashboard."""
    with shared_state.lock:
        tracker = shared_state.tracker
        distance = shared_state.distance
        
    if tracker is None:
        return jsonify({"error": "Tracker not initialized yet"}), 503
        
    # Translate internal state to dashboard UI state
    track_state = "IDLE"
    ui_mode = "STANDBY"
    target_label = None
    
    if tracker.state == "standby":
        track_state = "IDLE"
        ui_mode = "STANDBY"
    elif tracker.state == "tilt_homing":
        track_state = "SEARCHING"
        ui_mode = "MONITOR"
    elif tracker.state == "searching":
        ui_mode = "MONITOR"  # Could also be ENGAGE if we add that later
        
        if tracker.kalman.initialized and tracker.kalman.frames_without_detection == 0:
            track_state = "TRACKING"
            target_label = "TARGET"
        elif tracker.kalman.initialized:
            track_state = "CHASING"
            target_label = "TARGET"
        else:
            track_state = "SEARCHING"

    data = {
        "mode": ui_mode,
        "fps": int(1.0 / tracker.dt) if tracker.dt > 0 else 0,
        "tof_mm": distance,
        "sonar_mm": 0,
        "depth_mm": 0,
        "depth_thresh": 2500,
        "depth_enabled": False,
        "stm32_ok": True,  # Assume ok if we are running
        "pan_deg": round(tracker.curr_pan_angle, 1),
        "tilt_deg": round(tracker.curr_tilt_angle, 1),
        "track_state": track_state,
        "track_id": 1 if target_label else None,
        "target_label": target_label,
        "target_conf": 99 if target_label else 0,
        "laser_active": tracker.laser._is_firing,
        "engagements": []
    }
    return jsonify(data)

@app.route('/cmd/<cmd>')
def command(cmd):
    """Handles commands from the dashboard."""
    with shared_state.lock:
        tracker = shared_state.tracker
        
    if tracker is None:
        return jsonify({"status": "error"}), 503

    if cmd == 'reset':
        tracker.state = 'tilt_homing'
    elif cmd.startswith('mode/'):
        mode = cmd.split('/')[1]
        if mode == 'standby':
            tracker.state = 'standby'
        elif mode == 'monitor':
            # Restart searching if it was on standby
            if tracker.state == 'standby':
                tracker.state = 'tilt_homing' 
        elif mode == 'engage':
            # Custom logic for engage, here we just resume searching
            if tracker.state == 'standby':
                tracker.state = 'tilt_homing'
        elif mode == 'abort':
            tracker.state = 'standby'
            tracker.laser.cleanup()
            
    return jsonify({"status": "ok"})

def run_server(host='0.0.0.0', port=5000):
    """Starts the Flask server. Meant to be run in a daemon thread."""
    print(f"Starting Web Dashboard at http://{host}:{port}/")
    app.run(host=host, port=port, debug=False, use_reloader=False)

def start_background_server():
    """Spawns the Flask server thread."""
    t = threading.Thread(target=run_server, daemon=True)
    t.start()
    return t

def update_state(frame, tracker_instance, dist):
    """Called by main_headless.py to push latest state."""
    with shared_state.lock:
        shared_state.latest_frame = frame
        shared_state.tracker = tracker_instance
        shared_state.distance = dist
