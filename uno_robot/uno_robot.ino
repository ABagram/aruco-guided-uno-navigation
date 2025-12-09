/*
  ARDUINO UNO R3 - Obstacle Avoidance and Communication Code
  Controls motors, reads Ultrasonic, communicates status to ESP32 (A2/A3).
*/
#include <AFMotor.h>
#include <SoftwareSerial.h> 

// --- Serial Communication ---
// Arduino RX (From ESP32 TX) is Pin A3 (D17) 
// Arduino TX (To ESP32 RX) is Pin A2 (D16) - MUST USE VOLTAGE DIVIDER
SoftwareSerial espSerial(A3, A2); 

// --- Sensor Configuration ---
#define Speed 180  
#define Trig 8      
#define Echo 9      
#define OBSTACLE_THRESHOLD 10 

// --- Navigation State ---
String navCommand = "STOP"; 
unsigned long stopStartTime = 0;
const long STATION_STOP_DURATION = 10000; // 10 seconds

// --- Global Variables ---
int distance;
String currentAction = "Init"; 
int currentStationStop = 0; // 0 means not currently stopping at a station

// --- Motor Shield Objects ---
AF_DCMotor M1(1); AF_DCMotor M2(2); AF_DCMotor M3(3); AF_DCMotor M4(4);

// --- FUNCTION PROTOTYPES ---
void sendStatusToESP32(int dist, String action); // Removed stationStop from args
int ultrasonic();

void setup() {
  Serial.begin(9600); 
  espSerial.begin(9600); 
  
  pinMode(Trig, OUTPUT); pinMode(Echo, INPUT);
  
  M1.setSpeed(Speed); M2.setSpeed(Speed); M3.setSpeed(Speed); M4.setSpeed(Speed);

  Serial.println("UNO Initialized. Waiting for ESP32 command.");
  delay(1000);
}

void loop() {
  // 1. Check for command from ESP32
  if (espSerial.available()) {
    String incomingData = espSerial.readStringUntil('\n');
    if (incomingData.startsWith("CMD:")) {
        String fullCommand = incomingData.substring(4);
        
        // Check for STOP_STATION command, which contains the station ID (e.g., STOP_STATION1)
        if (fullCommand.startsWith("STOP_STATION")) {
            // Extract the station ID (e.g., '1', '2', or '3')
            String idStr = fullCommand.substring(12);
            if (idStr.length() > 0) {
                currentStationStop = idStr.toInt(); // Save the actual station ID
                stopStartTime = millis();           // Start the timer
                navCommand = "STOP_STATION";        // Set command to start loop execution
                Stop();
                currentAction = "STARTING_STOP";
            }
        } else {
            // Regular navigation commands (FORWARD, TURN_LEFT, etc.)
            navCommand = fullCommand;
        }
    }
  }

  // 2. Read Sensors (Ultrasonic only)
  distance = ultrasonic();
  
  // 3. Navigation and Action Logic
  
  // --- A. Station Stop Logic (Active Stop) ---
  if (stopStartTime > 0) {
      if (millis() - stopStartTime < STATION_STOP_DURATION) {
          // Still in the stop window
          Stop();
          currentAction = "STOPPING_STATION_T:" + String((STATION_STOP_DURATION - (millis() - stopStartTime)) / 1000);
          
      } else {
          // 10-second stop is over. Signal the ESP32.
          Serial.print("Station Stop finished: "); Serial.println(currentStationStop);
          
          // CRITICAL FIX: Send the correct station ID and clear the flag.
          espSerial.print("STOP_END:" + String(currentStationStop) + "\n");
          
          // Reset stop variables
          stopStartTime = 0;
          currentStationStop = 0; // Clear the station flag
          navCommand = "FORWARD"; // Force transition to FORWARD
      }
      // Send status and immediately return to loop start to avoid blocking delay(100)
      sendStatusToESP32(distance, currentAction);
      return; 
  }

  // --- B. Obstacle Avoidance Logic (Highest precedence) ---
  if (distance <= OBSTACLE_THRESHOLD) {
    currentAction = "OBSTACLE";
    Stop();
    // Avoidance Strategy: Back up and turn right
    backward(); delay(200); Stop();
    turnright(); delay(500); Stop(); 
    currentAction = "TURN_RIGHT_SEARCH"; 
    
  } 
  // --- C. Flask Command Execution ---
  else {
    if (navCommand.equals("FORWARD")) {
      forward();
      currentAction = "FORWARD_NAV";
    } else if (navCommand.equals("TURN_LEFT")) {
      turnleft();
      delay(50); 
      Stop();
      currentAction = "TURN_LEFT_CMD";
    } else if (navCommand.equals("TURN_RIGHT")) {
      turnright();
      delay(50); 
      Stop();
      currentAction = "TURN_RIGHT_CMD";
    } else if (navCommand.equals("STOP")) {
        Stop();
        currentAction = "STOP_IDLE";
    }
    // The STOP_STATION case is handled in Section A by setting stopStartTime
    else {
        Stop();
        currentAction = "WAITING_CMD";
    }
  }
  
  // 4. Send combined status to ESP32
  sendStatusToESP32(distance, currentAction);
  delay(100); // Wait 100ms before next full loop
}

// --- Status Sender ---
void sendStatusToESP32(int dist, String action) {
  // Format: D:10|A:Forward
  String data = "D:" + String(dist) + 
                "|A:" + action + 
                "\n";
  espSerial.print(data);
}

// --- Sensor Functions ---
int ultrasonic() {
  digitalWrite(Trig, LOW); delayMicroseconds(4);
  digitalWrite(Trig, HIGH); delayMicroseconds(10);
  digitalWrite(Trig, LOW);
  long t = pulseIn(Echo, HIGH);
  long cm = t / 29 / 2; 
  return cm;
}

// --- Movement Functions (Unchanged) ---
void forward() {
  M1.run(FORWARD); M2.run(FORWARD); M3.run(FORWARD); M4.run(FORWARD);
}
void backward() {
  M1.run(BACKWARD); M2.run(BACKWARD); M3.run(FORWARD); M4.run(FORWARD);
}
void turnleft() {
  M1.run(BACKWARD); M2.run(BACKWARD); M3.run(FORWARD); M4.run(FORWARD);
}
void turnright() {
  M1.run(FORWARD); M2.run(FORWARD); M3.run(BACKWARD); M4.run(BACKWARD);
}
void Stop() {
  M1.run(RELEASE); M2.run(RELEASE); M3.run(RELEASE); M4.run(RELEASE);
}