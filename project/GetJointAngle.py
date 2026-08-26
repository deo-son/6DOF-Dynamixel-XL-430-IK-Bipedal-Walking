import os
import time
import matplotlib.pyplot as plt
from dynamixel_sdk import *

# --- 1. 통신 및 기본 설정 ---
PORT_NAME = 'COM6'      
BAUDRATE = 57600
PROTOCOL_VERSION = 2.0

ADDR_TORQUE_ENABLE = 64
ADDR_PRESENT_POSITION = 132
data_length_4byte = 4

DXL_IDS = [1, 2, 3, 4, 5, 6]
DIR_SIGN = {
    1: 1,  2: -1,  
    3: -1, 4: 1,   
    5: 1,  6: -1   
}

def get_signed_position(raw_value):
    if raw_value > 2147483647:
        return raw_value - 4294967296
    return raw_value

portHandler = PortHandler(PORT_NAME)
packetHandler = PacketHandler(PROTOCOL_VERSION)

if not portHandler.openPort() or not portHandler.setBaudRate(BAUDRATE):
    print("포트 연결 실패")
    quit()

groupSyncRead  = GroupSyncRead(portHandler, packetHandler, ADDR_PRESENT_POSITION, data_length_4byte)

# --- 2. 다이렉트 티칭 모드 진입 (토크 해제) ---
print("\n[모터 초기화 중...]")
for dxl_id in DXL_IDS:
    # ★ 사람이 손으로 움직일 수 있도록 토크를 완전히 해제합니다.
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, 0)
    groupSyncRead.addParam(dxl_id)

print("\n=== 다이렉트 티칭(Direct Teaching) 모드 시작 ===")
print("1. 먼저 로봇을 직립(0도) 자세로 반듯하게 세워주세요.")
input("완료되면 Enter를 눌러 기준점(Offset)을 캡처합니다...")

initial_offsets = {}
groupSyncRead.txRxPacket()
for dxl_id in DXL_IDS:
    raw_pos = groupSyncRead.getData(dxl_id, ADDR_PRESENT_POSITION, data_length_4byte)
    initial_offsets[dxl_id] = get_signed_position(raw_pos)

print(">> 기준점 캡처 완료!\n")
print("-" * 50)
print("이제 원하는 자세로 로봇을 구부린 뒤 Enter를 누르면 해당 자세가 저장됩니다.")
print("종료하고 그래프를 보려면 'q'를 입력하고 Enter를 누르세요.")
print("-" * 50)

# --- 3. 키프레임 캡처 루프 ---
captured_degrees = {dxl_id: [] for dxl_id in DXL_IDS}
frame_count = 1

while True:
    user_input = input(f"\n[자세 {frame_count}] 캡처하려면 Enter (종료는 'q'): ")
    
    if user_input.lower() == 'q':
        break
        
    groupSyncRead.txRxPacket()
    
    print(f"--- Frame {frame_count} 데이터 ---")
    for dxl_id in DXL_IDS:
        raw_pos = groupSyncRead.getData(dxl_id, ADDR_PRESENT_POSITION, data_length_4byte)
        present_pulse = get_signed_position(raw_pos)
        
        # 펄스 차이를 실제 각도로 변환 (방향 부호 역적용)
        pulse_diff = present_pulse - initial_offsets[dxl_id]
        degree = (pulse_diff / 4096.0) * 360.0 * DIR_SIGN[dxl_id]
        
        captured_degrees[dxl_id].append(degree)
        print(f" ID {dxl_id}: {degree:6.2f} 도")
        
    frame_count += 1

# 통신 포트 닫기
portHandler.closePort()
print("\n포트가 닫혔습니다. 그래프를 생성합니다...")

# --- 4. 캡처 데이터 시각화 (Plot) ---
# x축 데이터 (프레임 번호)
x_frames = range(1, len(captured_degrees[1]) + 1)

plt.figure(figsize=(10, 6))

# Left Leg Plot (실선)
plt.plot(x_frames, captured_degrees[1], 'r-', marker='o', label='ID 1 (L_Thigh)')
plt.plot(x_frames, captured_degrees[3], 'g-', marker='o', label='ID 3 (L_Calf)')
plt.plot(x_frames, captured_degrees[5], 'b-', marker='o', label='ID 5 (L_Ankle)')

# Right Leg Plot (점선)
plt.plot(x_frames, captured_degrees[2], 'r--', marker='x', label='ID 2 (R_Thigh)')
plt.plot(x_frames, captured_degrees[4], 'g--', marker='x', label='ID 4 (R_Calf)')
plt.plot(x_frames, captured_degrees[6], 'b--', marker='x', label='ID 6 (R_Ankle)')

plt.title('Direct Teaching Motor Trajectories')
plt.xlabel('Key Frame Number')
plt.ylabel('Angle (Degree)')
plt.grid(True)
plt.legend()
plt.xticks(x_frames) # x축을 정수 프레임 번호로 표시

# 창을 띄웁니다
plt.show()