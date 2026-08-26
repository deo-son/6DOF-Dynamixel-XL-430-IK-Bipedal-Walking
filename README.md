# 6-DOF Bipedal Robot Forward Kinematics Walking

An implementation of forward kinematics trajectory generation and multi-joint synchronization for a 6-DOF bipedal robot using direct kinesthetic teaching.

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
* **Mapping & Direction Definition**

| Joint Name | Left Leg ID | Right Leg ID | Direction Sign (Left / Right) |
| :--- | :---: | :---: | :---: |
| **Thigh (Hip Pitch)** | ID 1 | ID 2 | `+1` / `-1` |
| **Calf (Knee Pitch)** | ID 3 | ID 4 | `-1` / `+1` |
| **Ankle (Ankle Roll)** | ID 5 | ID 6 | `+1` / `-1` |

---

## 💡Troubleshooting

### 1. Counterweight Integration for Lateral Balance
* **Problem:** When rotating the ankle roll joint for lateral weight shifting, the elevated Center of Mass (CoM) caused the stance foot to tilt, resulting in the torso floating off the ground and losing stable surface contact.
* **Solution:** Leveraged the hollow internal cavity of the foot frame to embed ballast counterweights. This lowered the overall CoM and ensured flat, continuous ground contact during single-support phases.

### 2. Direct Kinesthetic Teaching over Manual Angle Heuristics
* **Approach:** Instead of manually specifying predefined theoretical joint angles—which often neglect real-world factors like friction, backlash, and mass imbalance—realistic joint profiles were captured via **direct kinesthetic teaching** (manually manipulating the passive robot into stable key poses).
* **Trajectory Interpolation:** Captured keyframes were interpolated across a 5-stage Finite State Machine (FSM) using a cosine-based smooth step function to eliminate kinematic jerks:
  $$q(t) = q_{\text{start}} + (q_{\text{end}} - q_{\text{start}}) \times \frac{1 - \cos(\pi \cdot t / N)}{2}$$

---

## 🔗 Documentation
* **Detailed Technical Log:** [Notion Project Page](https://app.notion.com/p/6-DOF-Bipedal-Robot-Inverse-Kinematics-3990b766915680fe853fd2366789cd57)
