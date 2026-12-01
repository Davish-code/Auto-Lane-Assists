```mermaid
graph TD
    %% Styling Classes for GitHub Dark/Light Mode
    classDef input fill:#2b3137,stroke:#586069,stroke-width:2px,color:#fff;
    classDef brain fill:#0366d6,stroke:#000,stroke-width:1px,color:#fff;
    classDef edge fill:#28a745,stroke:#000,stroke-width:1px,color:#fff;
    classDef hardware fill:#d73a49,stroke:#000,stroke-width:1px,color:#fff;
    classDef output fill:#2b3137,stroke:#28a745,stroke-width:2px,color:#fff;
    subgraph Data Sources [Input Layer]
        A[Driver Monitoring Camera<br>MediaPipe EAR]:::input
        B[Road Vision Camera<br>OpenCV & YOLOv8]:::input
        C[HC-SR04 Ultrasonic<br>Hardware Proximity Radar]:::hardware
    end
    subgraph CoreHub [The Brain - Python Backend]
        D[ADAS System Controller<br>State Machine & Logic Engine]:::brain
        E[Interactive Executive HUD<br>Vehicle Safety Matrix]:::brain
    end
    subgraph EdgeCompute [The Muscle - Hardware Edge]
        F{ESP32 Sensor Fusion API<br>Wi-Fi UDP Receiver}:::edge
    end
    subgraph Physical Actuation [Action Layer]
        G[Autonomous Corrective Action<br>L298N Braking & S-Curve]:::output
        H[Multi-Modal Alert System<br>3-Level LEDs & Buzzer]:::hardware
        I((Optimized Safe<br>Driving Operations)):::edge
    end
    %% Routing Data
    A -->|Drowsiness Target| D
    B -->|Lane Geometry / Hazards| D
    D -->|Telemetry Feed| E
    D -->|UDP Command Character| F
    %% Hardware Failsafe Override
    C -.->|Direct Hardware AEB Override<br>Bypasses Wi-Fi| F
    %% Actuation Execution
    F -->|PWM Signals| G
    F -->|GPIO High/Low| H
    G --> I
    H --> I
```
  # ADAS Autonomous Rover: Edge-Compute & Computer Vision

![Project Status](https://img.shields.io/badge/Status-Active-success)
![Hardware](https://img.shields.io/badge/Hardware-ESP32%20%7C%20L298N-blue)
![Software](https://img.shields.io/badge/Software-Python%20%7C%20C%2B%2B-yellow)

## 📌 Project Overview
This project is a miniature Advanced Driver Assistance System (ADAS) demonstrating a distributed processing architecture. Heavy computational tasks (Computer Vision, Machine Learning) are offloaded to a central processing hub (Python/Flask backend), while physical actuation and hardware-level safety overrides are executed by a low-latency ESP32 microcontroller at the edge.

## 🏗️ Core System Architecture

### 1. The Brain (Central Vision & Processing - Python)
*   **Driver Monitoring System (DMS):** Utilizes MediaPipe facial landmarks to calculate the Eye Aspect Ratio (EAR). Drops below the critical threshold trigger the drowsiness state machine.
*   **Lane Keep Assist (LKA):** Processes live road feeds via OpenCV (Gaussian blurring, binary thresholding). It dynamically calculates pixel density to determine safe shoulder lanes for emergency pull-overs.
*   **Object Detection:** Integrates YOLOv8 (`yolov8n.pt`) for real-time hazard identification.

### 2. The Bridge (Telemetry - Wi-Fi UDP)
*   To guarantee real-time hardware response and bypass heavy TCP handshakes, the Python server streams 1-byte control characters over a 2.4GHz Wi-Fi UDP socket directly to the ESP32.

### 3. The Muscle (Edge Actuation - ESP32 C++)
*   **Hardware FSM:** The ESP32 parses incoming UDP packets and maps them to differential steering PWM logic via an L298N motor driver, executing smooth S-curve lane shifts.
*   **3-Level Security Protocol:** Dynamically controls an escalating sequence of physical LEDs and a buzzer based on the severity of the ADAS warning state.
*   **Hardware AEB (Autonomous Emergency Braking):** A front-mounted HC-SR04 ultrasonic sensor operates independently of the network. If an obstacle breaches the proximity threshold, the ESP32 overrides all UDP commands and triggers an immediate physical brake.

## 🗂️ Repository Structure
*   `/esp32_adas_firmware` - Contains the C++ firmware for the ESP32 edge controller.
*   `app.py` - The Flask web server and primary Python state machine.
*   `/templates` & `/static` - Frontend HTML/CSS assets for the ADAS safety cockpit HUD.
*   `face_landmarker.task` - MediaPipe model weights for EAR calculation.
*   `yolov8n.pt` - YOLOv8 nano weights for object detection.

## ⚙️ Hardware Stack
*   **Microcontroller:** ESP32 Dev Module
*   **Motor Driver:** L298N Dual H-Bridge
*   **Power:** 7.4V 2600mAh Li-ion pack (stepped down via Buck Converter)
*   **Sensors:** HC-SR04 Ultrasonic (Front-mounted)
*   **Vision:** 2x Webcams (Driver-facing IR, Road-facing RGB)

## 🚀 Setup & Execution
1. Install Python dependencies: `pip install -r requirements.txt` (Ensure OpenCV, Flask, Ultralytics, and MediaPipe are installed).
2. Flash the C++ firmware to the ESP32 using the Arduino IDE (Set Baud Rate to 115200).
3. Connect the ESP32 to the designated 2.4GHz Wi-Fi Hotspot.
4. Run the Python backend: `python app.py`
5. Access the live telemetry HUD via your local web browser.

## Contributors
1. Davish Talreja
2. Sarthak Dhillon
3. Garvit
4. Prakhar Dubey
5. Dipanjan Dhar