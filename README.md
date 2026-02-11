# Self-Balancing Robot with PID Control

A sophisticated Arduino-based self-balancing robot featuring triple PID control, MPU6050 gyroscope integration, and a robotic arm for object manipulation.

## 🎯 Project Overview

This project implements a two-wheeled self-balancing robot that maintains its vertical orientation using a sophisticated triple-PID control system. The robot features:

- **Self-balancing** using MPU6050 IMU sensor with DMP
- **Bluetooth control** for wireless operation
- **Robotic arm** with gripper for object manipulation
- **Encoder feedback** for precise movement control (720 PPR)
- **Variable speed control** with 6 adjustable speed levels
- **Smooth servo movements** for reliable object handling

## 📸 Robot Showcase

### Photos

<div align="center">
  <img src="images/image1.jpeg" alt="Self-Balancing Robot - View 1" width="400"/>
  <img src="images/image2.jpeg" alt="Self-Balancing Robot - View 2" width="400"/>
  <img src="images/Image3.jpeg" alt="Self-Balancing Robot - View 3" width="400"/>
</div>

### Circuit Diagram

<div align="center">
  <img src="images/circuit_design.jpeg" alt="Circuit Diagram" width="600"/>
</div>

### Demo Video

> 🎥 **Demo Video:** [Watch the robot in action!](YOUR_VIDEO_LINK_HERE)
>
> Replace `YOUR_VIDEO_LINK_HERE` with your YouTube, Google Drive, or any video hosting link.

---

## 🔧 Hardware Components

| Component | Specification |
|-----------|--------------|
| **Microcontroller** | Arduino Uno/Nano/Mega compatible |
| **IMU Sensor** | MPU6050 (6-axis gyroscope + accelerometer) |
| **Motors** | N20 gear motor |
| **Motor Driver** | L298N H-Bridge or similar dual motor driver |
| **Servos** | 2x SG90 or similar hobby servos |
| **Communication** | HC-05 or HC-06 Bluetooth module |
| **Buzzer** | Piezo buzzer for audio feedback |
| **Power** | 7.4V - 12V battery (2S/3S LiPo recommended) |

## 📐 Wiring Diagram

### Motor Driver Connections
```
Motor Driver → Arduino
enableMotor1 = Pin 6    (PWM - Left Motor Speed)
motor1Pin1   = Pin A2   (Left Motor Direction)
motor1Pin2   = Pin A3   (Left Motor Direction)

enableMotor2 = Pin 5    (PWM - Right Motor Speed)
motor2Pin1   = Pin 4    (Right Motor Direction)
motor2Pin2   = Pin 9    (Right Motor Direction)
```

### Encoder Connections
```
Left Encoder:
  encodPinAL = Pin 2  (Interrupt - Channel A)
  encodPinBL = Pin 7  (Channel B)

Right Encoder:
  encodPinAR = Pin 8  (Channel A)
  encodPinBR = Pin 3  (Interrupt - Channel B)
```

### Servo Connections
```
Servo 1 (Gripper)  = Pin 11
Servo 2 (Arm)      = Pin 13
```

### MPU6050 (I2C)
```
SDA = Pin A4
SCL = Pin A5
VCC = 5V
GND = GND
```

### Other Components
```
Buzzer = Pin 12
```

## 🚀 Installation & Setup

### 1. Install Arduino IDE
Download and install the [Arduino IDE](https://www.arduino.cc/en/software) (version 1.8.x or 2.x)

### 2. Install Required Libraries

Open Arduino IDE and install these libraries via **Sketch → Include Library → Manage Libraries**:

1. **PID_v1** by Brett Beauregard
2. **Wire** (Built-in)
3. **Servo** (Built-in)

### 3. Install I2Cdev and MPU6050 Libraries

The `I2Cdev` and `MPU6050` libraries are included in this repository. Copy them to your Arduino libraries folder:

**Windows:** `Documents/Arduino/libraries/`  
**Mac:** `~/Documents/Arduino/libraries/`  
**Linux:** `~/Arduino/libraries/`

After copying:
1. Copy `I2Cdev/` folder to the libraries directory
2. Copy `MPU6050/` folder to the libraries directory
3. Restart Arduino IDE

### 4. Upload the Code

1. Open `code.ino` in Arduino IDE
2. Select your Arduino board: **Tools → Board**
3. Select the correct COM port: **Tools → Port**
4. Click **Upload** (→) button

## 🎮 Bluetooth Control Commands

Connect to the robot using a Bluetooth serial terminal app and send these commands:

### Movement Commands
| Command | Action |
|---------|--------|
| `F` | Move Forward |
| `B` | Move Backward |
| `L` | Turn Left |
| `R` | Turn Right |
| `E` | Forward + Right |
| `Q` | Forward + Left |
| `C` | Backward + Right |
| `Z` | Backward + Left |
| `S` | Stop (all motion) |

### Speed Control
| Command | Speed Level |
|---------|-------------|
| `K0` | Speed 1 (Slowest) |
| `K1` | Speed 2 |
| `K2` | Speed 3 |
| `K3` | Speed 4 |
| `K4` | Speed 5 |
| `K5` | Speed 6 (Fastest) |

### Gripper & Arm Control
| Command | Action |
|---------|--------|
| `X` | Close gripper (grab object) |
| `Y` | Open gripper (release object) |
| `M` | Move arm up (decrease angle by 10°) |
| `N` | Move arm down (increase angle by 10°) |

### Buzzer Control
| Command | Action |
|---------|--------|
| `J0` | Turn buzzer ON (1500 Hz tone) |
| `J1` | Turn buzzer OFF |

## ⚙️ Calibration

### MPU6050 Sensor Calibration

**Important:** Calibrate the MPU6050 before first use for optimal balance performance.

1. Upload `MPU6050_Calibration.ino` to your Arduino
2. Open Serial Monitor (9600 baud)
3. Place the robot on a flat, stable surface
4. Send any character to begin calibration
5. Wait ~30 seconds for calibration to complete
6. Note the offset values displayed in the Serial Monitor

7. Update `code.ino` with the calibration offsets (around line 185):

```cpp
// Replace these lines:
mpu.setXAccelOffset(0); 
mpu.setYAccelOffset(0); 
mpu.setZAccelOffset(0);   
mpu.setXGyroOffset(0);
mpu.setYGyroOffset(0);
mpu.setZGyroOffset(0);

// With your calibrated values:
mpu.setXAccelOffset(-4556);  // Your value here
mpu.setYAccelOffset(-3169);  // Your value here
mpu.setZAccelOffset(688);    // Your value here
mpu.setXGyroOffset(116);     // Your value here
mpu.setYGyroOffset(8);       // Your value here
mpu.setZGyroOffset(-2);      // Your value here
```

### PID Tuning

The default PID parameters work well for most builds, but you may need to adjust based on your robot's characteristics:

#### Pitch PID (Balance Control)
```cpp
PID_PITCH_KP = 22.5    // Increase for faster response
PID_PITCH_KI = 275     // Increase to eliminate steady-state error
PID_PITCH_KD = 1.1     // Increase to reduce oscillations
```

#### Yaw PID (Rotation Control)
```cpp
PID_YAW_KP = 1.2       // Increase for sharper turns
PID_YAW_KI = 3.00      // Increase for consistent rotation speed
PID_YAW_KD = 0         // Usually kept at 0
```

#### Setpoint PID (Velocity Control)
```cpp
PID_SETPOINT_KP = 0.14      // Adjust for velocity response
PID_SETPOINT_KI = 2.0       // Adjust for velocity tracking
PID_SETPOINT_KD = 0.00002   // Fine-tuning parameter
```

### Pitch Angle Offset

Adjust `SETPOINT_PITCH_ANGLE_OFFSET` (line 53) if the robot leans forward or backward when balanced:

```cpp
#define SETPOINT_PITCH_ANGLE_OFFSET -1.19  // Adjust this value
```

- If robot leans **forward**, **decrease** this value (e.g., -1.5)
- If robot leans **backward**, **increase** this value (e.g., -0.8)

## 🔬 How It Works

### Triple PID Control System

The robot uses three cascaded PID controllers for stable operation:

1. **Pitch PID Controller**
   - **Input:** Pitch angle from MPU6050
   - **Output:** Motor speed adjustment
   - **Purpose:** Maintains vertical balance

2. **Yaw PID Controller**
   - **Input:** Yaw rotation rate from MPU6050
   - **Output:** Differential motor speed for turning
   - **Purpose:** Controls rotational movement

3. **Setpoint PID Controller**
   - **Input:** Average wheel velocity from encoders
   - **Output:** Adjusted pitch angle setpoint
   - **Purpose:** Enables controlled forward/backward movement

### Control Flow
```
User Command → Setpoint PID → Pitch Angle Target
                                      ↓
MPU6050 Data → Pitch PID → Motor Control ← Yaw PID ← Gyro Data
                                      ↓
                               Encoder Feedback
```

### Sensor Fusion

The MPU6050's **Digital Motion Processor (DMP)** fuses gyroscope and accelerometer data using quaternion mathematics, providing:
- Accurate orientation estimation
- Drift-free angle measurements
- Low computational overhead on the Arduino

## 📱 Recommended Bluetooth Apps

### Android
- [Serial Bluetooth Terminal](https://play.google.com/store/apps/details?id=de.kai_morich.serial_bluetooth_terminal) - Simple and reliable
- [Bluetooth Electronics](https://play.google.com/store/apps/details?id=com.keuwl.arduinobluetooth) - Custom UI support

### iOS
- [LightBlue Explorer](https://apps.apple.com/app/lightblue-explorer/id557428110)
- [Bluefruit Connect](https://apps.apple.com/app/bluefruit-connect/id830125974)

## 🛠️ Troubleshooting

### Robot Falls Over Immediately

**Possible Causes:**
- MPU6050 not properly connected or initialized
- MPU6050 needs calibration
- PID gains too aggressive
- Robot not starting in vertical position

**Solutions:**
1. Check MPU6050 I2C connections (SDA, SCL)
2. Run calibration procedure
3. Reduce `PID_PITCH_KI` by 50% and test
4. Hold robot vertical when powering on

### Motors Don't Respond

**Possible Causes:**
- Incorrect motor driver wiring
- Insufficient power supply
- Encoder connections reversed

**Solutions:**
1. Verify all motor driver connections
2. Check battery voltage (should be 7.4V minimum)
3. Test motor driver independently
4. Swap encoder A/B channels if motion is erratic

### Bluetooth Not Connecting

**Possible Causes:**
- Wrong baud rate
- TX/RX connections swapped
- Bluetooth module not paired

**Solutions:**
1. Verify baud rate is **9600** in both code and terminal app
2. Check HC-05 wiring (Arduino TX → HC-05 RX, Arduino RX → HC-05 TX)
3. Pair with Bluetooth module (default PIN: 1234 or 0000)
4. Power cycle the Bluetooth module

### Unstable or Jittery Movement

**Possible Causes:**
- PID derivative gain too high
- Voltage drop during operation
- Mechanical play in wheels/gears
- Motor deadzone too low

**Solutions:**
1. Reduce `PID_PITCH_KD` by 50%
2. Use higher capacity battery
3. Check for loose mechanical connections
4. Increase `MIN_ABSOLUTE_SPEED` (currently 30)

### Servo Movements Are Jerky

**Possible Causes:**
- Insufficient power supply current
- Electrical noise on servo power lines
- Mechanical binding

**Solutions:**
1. Use separate power supply for servos (5-6V regulated)
2. Add 100-470µF capacitors near servo power connections
3. Check servo rotation isn't mechanically blocked

### Robot Drifts in One Direction

**Possible Causes:**
- MPU6050 not calibrated properly
- Uneven wheel sizes
- Motor speed mismatch
- Weight distribution unbalanced

**Solutions:**
1. Re-run MPU6050 calibration
2. Adjust `SETPOINT_PITCH_ANGLE_OFFSET`
3. Check wheel diameters are identical
4. Balance weight distribution evenly

## 📚 Technical References

This project uses the following open-source libraries:

- **PID Library:** [Arduino-PID-Library](https://github.com/br3ttb/Arduino-PID-Library) by Brett Beauregard
- **MPU6050 Library:** [i2cdevlib](https://github.com/jrowberg/i2cdevlib) by Jeff Rowberg
- **I2Cdev Library:** [i2cdevlib](https://github.com/jrowberg/i2cdevlib) by Jeff Rowberg

### Additional Resources

- [MPU6050 Datasheet](https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Datasheet1.pdf)
- [PID Control Theory](https://en.wikipedia.org/wiki/PID_controller)
- [Quaternion Orientation](https://www.3dgep.com/understanding-quaternions/)

## 📄 License

This project is open-source and available for educational and personal use.

## 🤝 Contributing

Contributions are welcome! Feel free to:
- Report bugs or issues
- Suggest improvements
- Submit pull requests
- Share your build photos/videos

## 🌟 Showcase Your Build

Built this robot? We'd love to see it! Share your project by:
- Opening an issue with photos/videos
- Submitting improvements via pull request
- Tagging this repository in your social media posts

---

**If you found this project helpful, please ⭐ star this repository!**
