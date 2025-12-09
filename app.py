import cv2
import cv2.aruco as aruco
import numpy as np
import time
import threading
import requests
from flask import Flask, render_template, Response, jsonify

# --- FLASK CONFIGURATION ---
app = Flask(__name__)

# --- ARUCO Setup & Camera Calibration (UNCHANGED) ---
ARUCO_DICTIONARY = aruco.getPredefinedDictionary(aruco.DICT_6X6_250)
ARUCO_PARAMETERS = aruco.DetectorParameters()
ARUCO_PARAMETERS.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_NONE 

CAMERA_MATRIX = np.array([
    [600.0, 0.0, 320.0],
    [0.0, 600.0, 240.0],
    [0.0, 0.0, 1.0]
], dtype=np.float32)
DIST_COEFFS = np.zeros((4, 1), dtype=np.float32) 
ARUCO_SIZE_M = 0.05 

half_size = ARUCO_SIZE_M / 2.0
MARKER_POINTS = np.array([
    [-half_size, half_size, 0],
    [half_size, half_size, 0],
    [half_size, -half_size, 0],
    [-half_size, -half_size, 0]
], dtype=np.float32)

# --- ROBOT & DASHBOARD STATE ---
robot_state = {
    'distance_cm': 0,
    'action': 'Init',
    'distance_m': 0.0,
    'yaw_error_deg': 0.0, 
    'current_stop': 0,
    'wifi_rssi': 0,
    'cpu_temp': 0.0,
    'status_message': 'Initializing System...',
    'current_cycle': 1,       
    'station_flow': [1, 2, 3, 1],
    'target_station': 1,      
    'detected_markers': [],
    'target_is_in_view': False,
    'nav_command': 'STOP',
    'current_leg_start_time': time.time(),
    'current_stop_start_time': 0,
    'current_elapsed_time': 0.0,
    'temp_cycle_data': {}
}

# --- GLOBAL LOG ---
performance_log = [] 

# --- THREADING AND STREAMING ---
latest_processed_frame = None
frame_lock = threading.Lock()
CAMERA_URL = 0 
ESP32_IP = "192.168.1.3" 
ESP32_PORT = 80 
STATION_NAMES = {1: "Charging/Start", 2: "Loading", 3: "Unloading"}

# --- NAVIGATION CONSTANTS ---
NAV_THRESHOLD_M = 0.15 
TURN_COMMAND_THRESHOLD_DEG = 5.0

# --- HELPER FUNCTIONS ---
def get_next_station_id(current_target_id):
    flow = robot_state['station_flow']
    try:
        current_index = flow.index(current_target_id)
        next_index = (current_index + 1) % len(flow)
        return flow[next_index]
    except ValueError:
        return flow[0]

def get_target_marker_data(detected_markers, target_id):
    for marker in detected_markers:
        if marker['id'] == target_id:
            return marker
    return None

def journey_logic(target_marker_data):
    target_id = robot_state['target_station']
    current_station = robot_state['current_stop']
    
    if current_station != 0:
        robot_state['current_elapsed_time'] = time.time() - robot_state['current_stop_start_time']
        robot_state['status_message'] = f"Stopped at Station {current_station} ({STATION_NAMES[current_station]}) for offloading. Time elapsed: {robot_state['current_elapsed_time']:.1f}s"
        return "STOP" 
    
    robot_state['current_elapsed_time'] = time.time() - robot_state['current_leg_start_time']

    if target_marker_data:
        dist = target_marker_data['dist']
        yaw_error_deg = target_marker_data['yaw']

        if dist < NAV_THRESHOLD_M:
            prev_station_id = robot_state['station_flow'][robot_state['station_flow'].index(target_id) - 1]
            travel_time = time.time() - robot_state['current_leg_start_time']
            robot_state['temp_cycle_data'][f'Travel {prev_station_id}'] = travel_time
            
            robot_state['current_stop_start_time'] = time.time()
            robot_state['current_stop'] = target_id
            robot_state['status_message'] = f"Arrived at Station {target_id}. Initiating STOP_STATION."
            return "STOP_STATION" 

        elif abs(yaw_error_deg) > TURN_COMMAND_THRESHOLD_DEG:
            robot_state['status_message'] = f"Adjusting angle towards Station {target_id} (T: {robot_state['current_elapsed_time']:.1f}s)."
            return "TURN_RIGHT" if yaw_error_deg > 0 else "TURN_LEFT"

        else:
            robot_state['status_message'] = f"Moving FORWARD towards Station {target_id} (D:{dist:.2f}m, T: {robot_state['current_elapsed_time']:.1f}s)."
            return "FORWARD"

    else:
        robot_state['status_message'] = f"Searching for Station {target_id}. Proceeding FORWARD (Dead Reckoning, T: {robot_state['current_elapsed_time']:.1f}s)."
        return "FORWARD" 


def send_command_to_esp32(command):
    """Sends navigation command to the ESP32."""
    try:
        url = f"http://{ESP32_IP}:{ESP32_PORT}/command?c={command}"
        requests.get(url, timeout=0.05) 
    except requests.exceptions.RequestException:
        pass

def processing_and_streaming_loop():
    """Connects to Webcam, processes ArUco, and stores the frame and state."""
    global latest_processed_frame
    
    cap = cv2.VideoCapture(CAMERA_URL, cv2.CAP_DSHOW) 
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    
    if not cap.isOpened():
        print("Error: Cannot open camera.")
        return

    detector = aruco.ArucoDetector(ARUCO_DICTIONARY, ARUCO_PARAMETERS)

    while True:
        ret, frame = cap.read()
        if not ret:
            time.sleep(1)
            continue
        
        resized_frame = frame 
        gray = cv2.cvtColor(resized_frame, cv2.COLOR_BGR2GRAY)
        
        # --- 1. ARUCO DETECTION ---
        corners_list, ids_list, rejected = detector.detectMarkers(gray)
        
        frame_h, frame_w = resized_frame.shape[:2]
        image_center_x = frame_w / 2
        H_FOV = 60.0 
        
        detected_markers_list = []
        target_marker_data = None
        target_id = robot_state['target_station']
        
        # --- DEBUGGER VISUALS SETUP ---
        tolerance_width = int(frame_w * (TURN_COMMAND_THRESHOLD_DEG / 60.0))
        cv2.line(resized_frame, (int(image_center_x), 0), (int(image_center_x), frame_h), (0, 255, 255), 1)
        cv2.rectangle(resized_frame, 
                      (int(image_center_x + tolerance_width), 0), 
                      (int(image_center_x - tolerance_width), frame_h), 
                      (0, 255, 0), 2)


        if ids_list is not None and len(ids_list) > 0:
            
            for i in range(len(ids_list)):
                
                marker_id = ids_list[i][0]
                image_corners = corners_list[i][0]
                
                # --- POSE ESTIMATION (Robust solvePnP) ---
                success, rvecs, tvecs = cv2.solvePnP(
                    MARKER_POINTS, 
                    image_corners, 
                    CAMERA_MATRIX, 
                    DIST_COEFFS
                )
                
                if success:
                    cv2.drawFrameAxes(resized_frame, CAMERA_MATRIX, DIST_COEFFS, rvecs, tvecs, 0.05)
                    dist = np.linalg.norm(tvecs) 
                    center_x = np.mean(image_corners[:, 0])
                    pixel_error = center_x - image_center_x
                    yaw_error_deg = pixel_error / (frame_w / 2) * (H_FOV / 2) 

                    marker_data = {
                        'id': int(marker_id), 
                        'dist': float(dist), 
                        'yaw': float(yaw_error_deg)
                    }
                    detected_markers_list.append(marker_data)

                    if marker_id == target_id:
                        cv2.circle(resized_frame, (int(center_x), int(frame_h/2)), 10, (255, 0, 0), -1)
                        target_marker_data = marker_data
            
            cv2.aruco.drawDetectedMarkers(resized_frame.copy(), corners_list, ids_list)

        # --- 2. NAVIGATION DECISION ---
        nav_command = journey_logic(target_marker_data)
        
        # --- 3. SEND COMMAND & UPDATE STATE ---
        send_command_to_esp32(nav_command)
        
        robot_state['nav_command'] = nav_command
        robot_state['detected_markers'] = detected_markers_list
        robot_state['target_is_in_view'] = (target_marker_data is not None)
        robot_state['distance_m'] = target_marker_data['dist'] if target_marker_data else 0.0
        robot_state['yaw_error_deg'] = target_marker_data['yaw'] if target_marker_data else 0.0

        # --- 4. STORE PROCESSED FRAME IN MEMORY ---
        ret, buffer = cv2.imencode('.jpg', resized_frame, [int(cv2.IMWRITE_JPEG_QUALITY), 60]) 
        if ret:
            with frame_lock:
                latest_processed_frame = buffer.tobytes()
        
        time.sleep(0.01) 


# --- FLASK ROUTES ---

@app.route('/')
def index():
    return render_template('index.html', stations=STATION_NAMES, station_order=robot_state['station_flow'])

def buffer_generator():
    """Generates the MJPEG stream from the latest frame stored by the OpenCV thread."""
    global latest_processed_frame
    
    while latest_processed_frame is None:
        time.sleep(0.1)

    while True:
        with frame_lock:
            if latest_processed_frame is not None:
                yield (b'--frame\r\n'
                       b'Content-Type: image/jpeg\r\n\r\n' + latest_processed_frame + b'\r\n')
        time.sleep(0.02) 

@app.route('/video_feed')
def video_feed():
    """Returns the live video stream response."""
    return Response(buffer_generator(),
                    mimetype='multipart/x-mixed-replace; boundary=frame')

@app.route('/update_state', methods=['GET'])
def update_state():
    """Endpoint for the dashboard to pull the latest robot state."""
    detected_list_str = [
        f"ID: {m['id']} ({m['dist']:.2f}m) | Yaw: {m['yaw']:+.1f}°" 
        for m in robot_state['detected_markers']
    ]

    data = {
        'distance_m': f"{robot_state['distance_m']:.2f}",
        'distance_cm_uno': robot_state['distance_cm'],
        'action': robot_state['action'],
        'status_message': robot_state['status_message'],
        'nav_command': robot_state['nav_command'],
        'current_stop': robot_state['current_stop'],
        'wifi_rssi': robot_state['wifi_rssi'],
        'cpu_temp': f"{robot_state['cpu_temp']:.1f}",
        'yaw_error_deg': f"{robot_state['yaw_error_deg']:+.2f}",
        'current_cycle': robot_state['current_cycle'],
        'target_station': robot_state['target_station'],
        'target_is_in_view': robot_state['target_is_in_view'],
        'detected_markers_list': detected_list_str,
        'current_elapsed_time': f"{robot_state['current_elapsed_time']:.1f}",
        'performance_log': performance_log
    }
    return jsonify(data)

@app.route('/update', methods=['GET'])
def update_from_esp32():
    """Endpoint for ESP32 to push current status."""
    data_string = requests.args.get('data', '')
    
    if data_string:
        
        if data_string.startswith("STOP_END:"):
            finished_station_id = int(data_string.split(':')[1].strip())
            
            if robot_state['current_stop'] == finished_station_id:
                stop_time = time.time() - robot_state['current_stop_start_time']
                robot_state['temp_cycle_data'][f'Station {finished_station_id}'] = stop_time
                
                next_target_id = get_next_station_id(finished_station_id)
                robot_state['target_station'] = next_target_id
                
                robot_state['current_stop'] = 0 
                robot_state['current_leg_start_time'] = time.time()
                
                if next_target_id == robot_state['station_flow'][0]:
                    cycle_data = {
                        'cycle_num': robot_state['current_cycle'],
                        's1_time': robot_state['temp_cycle_data'].get('Station 1', 0.0),
                        't1_time': robot_state['temp_cycle_data'].get('Travel 1', 0.0),
                        's2_time': robot_state['temp_cycle_data'].get('Station 2', 0.0),
                        't2_time': robot_state['temp_cycle_data'].get('Travel 2', 0.0),
                        's3_time': robot_state['temp_cycle_data'].get('Station 3', 0.0),
                        't3_time': robot_state['temp_cycle_data'].get('Travel 3', 0.0),
                        'total_time': sum(robot_state['temp_cycle_data'].values())
                    }
                    performance_log.append(cycle_data)
                    robot_state['current_cycle'] += 1
                    robot_state['temp_cycle_data'] = {} 
                    
                print(f"Stop ended at {finished_station_id}. Next target: {robot_state['target_station']}")
            
        else:
            parts = data_string.split('|')
            for part in parts:
                if part.startswith("D:"):
                    robot_state['distance_cm'] = int(part[2:])
                elif part.startswith("A:"):
                    robot_state['action'] = part[2:]
                elif part.startswith("W:"):
                    robot_state['wifi_rssi'] = int(part[2:].replace('dBm', '').strip())
                elif part.startswith("T:"):
                    robot_state['cpu_temp'] = float(part[2:].replace('C', '').strip())

    return "OK"

if __name__ == '__main__':
    threading.Thread(target=processing_and_streaming_loop, daemon=True).start()
    app.run(host='0.0.0.0', port=5000, debug=False)