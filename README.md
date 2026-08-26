# 6-DOF Bipedal Robot Forward Kinematics Walking

An implementation of forward kinematics trajectory generation and multi-joint synchronization for a 6-DOF bipedal robot using direct teaching.

---

## 📌 Kinematic Architecture (6-DOF)
The robot comprises 3 degrees of freedom per leg designed for planar walking and lateral weight transfer:

* **Hip Joint (Pitch):** Sagittal swing and forward step progression
* **Knee Joint (Pitch):** leg flexion and extension
* **Ankle Joint (Roll):** Lateral weight shifting (Frontal plane balance)

---

## 🛠 Hardware Specification
* **Actuators:** DYNAMIXEL XL430-W250 ($6\times$)
  * Operating Mode: Extended Position Control Mode 
  * Position P-Gain: Adjusted to `2500` (Address 84) to provide sufficient torque for reaching the target position under the robot's physical load
* **Controller:** OpenRB-150 / PC Serial Interface (Python Dynamixel SDK)
* **Baud Rate & Protocol:** 57,600 bps / Protocol 2.0 with Sync Read/Write
* **Motor Direction Definition**

| Joint Name | Left Leg ID | Right Leg ID | Direction Sign (Left / Right) |
| :--- | :---: | :---: | :---: |
| **Thigh (Hip Pitch)** | ID 1 | ID 2 | `+1` / `-1` |
| **Calf (Knee Pitch)** | ID 3 | ID 4 | `-1` / `+1` |
| **Ankle (Ankle Roll)** | ID 5 | ID 6 | `+1` / `-1` |

---

## 💡Troubleshooting

### 1. Counterweight Integration for Lateral Balance
* **Problem:** Without enough downward pressure on the foot edges, the stance foot tilted when rotating the ankle roll joint.
* **Solution:** I inserted weights into the empty space inside the foot design to keep the foot flat and firmly pressed against the floor

### 2. Direct Teaching over Manual Angle Heuristics
* **Approach:** Instead of manually specifying predefined theoretical joint angles realistic joint profiles were captured via **direct teaching** (manually manipulating the robot into stable poses).
* **Trajectory Interpolation:** Captured keyframes were interpolated across a 5-stage Finite State Machine (FSM) using a cosine-based smooth step function to eliminate kinematic jerks:
  $$q(t) = q_{\text{start}} + (q_{\text{end}} - q_{\text{start}}) \times \frac{1 - \cos(\pi \cdot t / N)}{2}$$

---

## ⚙️ Customization & Execution Workflow

* The 5-stage FSM sequence is arbitrarily defined and can be freely modified or reconfigured directly in the source code.
  
### Usage
1. **`GetJointAngle.py` (Pose Capture)**:
   * Run this script to manually manipulate the robot into desired poses and read the corresponding joint angles.
2. **`KinematicsWalking.py` (Locomotion Execution)**:
   * Update the Target poses in this script with the captured angle values from `GetJointAngle.py`, then run it to execute the walking routine.

---

## 🔗 Documentation
* **Detailed Technical Log:** [Notion Project Page](https://app.notion.com/p/6-DOF-Bipedal-Robot-Inverse-Kinematics-3990b766915680fe853fd2366789cd57)
