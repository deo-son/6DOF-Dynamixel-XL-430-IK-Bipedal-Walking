import os
import time
import math
from dynamixel_sdk import *

# --- 1. 통신 및 기본 설정 ---
PORT_NAME = 'COM6'      
BAUDRATE = 57600
PROTOCOL_VERSION = 2.0

# 제어 테이블 주소
ADDR_OPERATING_MODE = 11
ADDR_TORQUE_ENABLE = 64
ADDR_POSITION_P_GAIN = 84  
ADDR_GOAL_POSITION = 116
ADDR_PRESENT_POSITION = 132

EXTENDED_POSITION_MODE = 4
data_length_4byte = 4

# 모터 ID 및 방향 부호 세팅
DXL_IDS = [1, 2, 3, 4, 5, 6]
DIR_SIGN = {
    1: 1,  2: -1,  # Thigh [+, -]
    3: -1, 4: 1,   # Calf  [-, +]
    5: 1,  6: -1   # Ankle [+, -]
}

# --- 2. 궤적 생성 및 헬퍼 함수 (사용자 수정 각도 반영) ---
def smooth_step(start, end, steps):
    return [start + (end - start) * (1 - math.cos(math.pi * i / (steps - 1))) / 2.0 for i in range(steps)]

def generate_walking_trajectory():
    frames = 150  # 4개의 자세 + 원점 복귀를 위해 총 150 프레임(5단계)으로 확장
    q_L_HP, q_L_KP, q_L_AR = [0.0]*frames, [0.0]*frames, [0.0]*frames
    q_R_HP, q_R_KP, q_R_AR = [0.0]*frames, [0.0]*frames, [0.0]*frames
    
    # 1단계 (Frame 0 ~ 30) -> [자세 1] 로 이동
    q_L_HP[0:30] = smooth_step(0, -4, 30)
    for i in range(30, frames): q_L_HP[i] = -4.0
    
    q_R_HP[0:30] = smooth_step(0, -1, 30)
    for i in range(30, frames): q_R_HP[i] = -1.0
    
    # ID 3(L_KP), 4(R_KP), 6(R_AR)은 1단계에서 거의 0도이므로 유지
    
    q_L_AR[0:30] = smooth_step(0, 20, 30)
    for i in range(30, frames): q_L_AR[i] = 20.0

    # 2단계 (Frame 30 ~ 60) -> [자세 2] 로 이동
    q_L_HP[30:60] = smooth_step(-4, -11, 30)
    for i in range(60, frames): q_L_HP[i] = -11.0
    
    q_R_HP[30:60] = smooth_step(-1, 46, 30)
    for i in range(60, frames): q_R_HP[i] = 46.0
    
    q_L_KP[30:60] = smooth_step(0, -15, 30)
    for i in range(60, frames): q_L_KP[i] = -15.0
    
    q_R_KP[30:60] = smooth_step(0, 40, 30)
    for i in range(60, frames): q_R_KP[i] = 40.0
    
    q_L_AR[30:60] = smooth_step(20, 24, 30)
    for i in range(60, frames): q_L_AR[i] = 24.0
    
    # ID 6(R_AR)은 2단계에서도 0 유지

    # 3단계 (Frame 60 ~ 90) -> [자세 3] 으로 이동
    q_L_HP[60:90] = smooth_step(-11, -13, 30)
    for i in range(90, frames): q_L_HP[i] = -13.0
    
    q_R_HP[60:90] = smooth_step(46, 51, 30)
    for i in range(90, frames): q_R_HP[i] = 51.0
    
    q_L_KP[60:90] = smooth_step(-15, -22, 30)
    for i in range(90, frames): q_L_KP[i] = -22.0
    
    q_R_KP[60:90] = smooth_step(40, 41, 30)
    for i in range(90, frames): q_R_KP[i] = 41.0
    
    q_L_AR[60:90] = smooth_step(24, -8, 30)
    for i in range(90, frames): q_L_AR[i] = -8.0
    
    q_R_AR[60:90] = smooth_step(0, 9, 30)
    for i in range(90, frames): q_R_AR[i] = 9.0

    # 4단계 (Frame 90 ~ 120) -> [자세 4] 로 이동
    q_L_HP[90:120] = smooth_step(-13, -4, 30)
    for i in range(120, frames): q_L_HP[i] = -4.0
    
    q_R_HP[90:120] = smooth_step(51, -8, 30)
    for i in range(120, frames): q_R_HP[i] = -8.0
    
    q_L_KP[90:120] = smooth_step(-22, 2, 30)
    for i in range(120, frames): q_L_KP[i] = 2.0
    
    q_R_KP[90:120] = smooth_step(41, -3, 30)
    for i in range(120, frames): q_R_KP[i] = -3.0
    
    q_L_AR[90:120] = smooth_step(-8, 0, 30)
    for i in range(120, frames): q_L_AR[i] = 0.0
    
    q_R_AR[90:120] = smooth_step(9, 8, 30)
    for i in range(120, frames): q_R_AR[i] = 8.0

    # 5단계 (Frame 120 ~ 150) -> 원점(0도) 복귀
    q_L_HP[120:150] = smooth_step(-4, 0, 30)
    q_R_HP[120:150] = smooth_step(-8, 0, 30)
    q_L_KP[120:150] = smooth_step(2, 0, 30)
    q_R_KP[120:150] = smooth_step(-3, 0, 30)
    q_R_AR[120:150] = smooth_step(8, 0, 30)
    # L_AR은 이미 4단계에서 0도가 되었으므로 생략
    
    return {1: q_L_HP, 3: q_L_KP, 5: q_L_AR, 2: q_R_HP, 4: q_R_KP, 6: q_R_AR}
def get_signed_position(raw_value):
    if raw_value > 2147483647:
        return raw_value - 4294967296
    return raw_value

# --- 3. 통신 초기화 ---
portHandler = PortHandler(PORT_NAME)
packetHandler = PacketHandler(PROTOCOL_VERSION)

if not portHandler.openPort() or not portHandler.setBaudRate(BAUDRATE):
    print("포트 연결 실패")
    quit()

groupSyncWrite = GroupSyncWrite(portHandler, packetHandler, ADDR_GOAL_POSITION, data_length_4byte)
groupSyncRead  = GroupSyncRead(portHandler, packetHandler, ADDR_PRESENT_POSITION, data_length_4byte)

# --- 4. 모터 세팅 및 Offset 캡처 ---
print("\n[모터 세팅 진행 중...]")
for dxl_id in DXL_IDS:
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, 0)
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_OPERATING_MODE, EXTENDED_POSITION_MODE)
    packetHandler.write2ByteTxRx(portHandler, dxl_id, ADDR_POSITION_P_GAIN, 2500)
    groupSyncRead.addParam(dxl_id)

print("\n[영점 설정] 모든 모터의 토크가 풀려있습니다.")
input("손으로 로봇을 직립(0도) 자세로 반듯하게 세운 뒤 Enter를 누르세요...")

initial_offsets = {}
print("토크를 켜고 현재 위치를 영점으로 캡처합니다...")
for dxl_id in DXL_IDS:
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, 1)

groupSyncRead.txRxPacket()
for dxl_id in DXL_IDS:
    if groupSyncRead.isAvailable(dxl_id, ADDR_PRESENT_POSITION, data_length_4byte):
        raw_pos = groupSyncRead.getData(dxl_id, ADDR_PRESENT_POSITION, data_length_4byte)
        initial_offsets[dxl_id] = get_signed_position(raw_pos)
        print(f"ID {dxl_id} 영점 Offset: {initial_offsets[dxl_id]}")
    else:
        print(f"ID {dxl_id} 위치 읽기 실패! 하드웨어 연결을 확인하세요.")
        quit()

time.sleep(1)

# --- 5. 궤적 실행 루프 ---
trajectory = generate_walking_trajectory()
total_frames = len(trajectory[1])
print("\nWalking Simulation Started... (Press Ctrl+C to stop)")

# [추가] 프레임 타임아웃 제한 시간 (초)
FRAME_TIMEOUT = 0.05 

try:
    while True:
        for frame_idx in range(total_frames):
            target_pulses = {}
            
            # [전송부]
            for dxl_id in DXL_IDS:
                target_deg = trajectory[dxl_id][frame_idx]
                relative_pulse = int((target_deg / 360.0) * 4096.0 * DIR_SIGN[dxl_id])
                target_pulse = initial_offsets[dxl_id] + relative_pulse
                target_pulses[dxl_id] = target_pulse
                
                send_pulse = target_pulse & 0xFFFFFFFF
                param_goal_position = [
                    DXL_LOBYTE(DXL_LOWORD(send_pulse)), DXL_HIBYTE(DXL_LOWORD(send_pulse)),
                    DXL_LOBYTE(DXL_HIWORD(send_pulse)), DXL_HIBYTE(DXL_HIWORD(send_pulse))
                ]
                groupSyncWrite.addParam(dxl_id, param_goal_position)
            
            groupSyncWrite.txPacket()
            groupSyncWrite.clearParam()
            
            # [수신부] 도달 대기 루프 (Timeout 추가)
            start_time = time.time()
            
            while True:
                # 타임아웃 검사: 일정 시간이 지나면 완벽히 도달 못해도 다음 프레임으로 강제 이동
                if time.time() - start_time > FRAME_TIMEOUT:
                    break
                    
                groupSyncRead.txRxPacket()
                all_reached = True
                
                for dxl_id in DXL_IDS:
                    if groupSyncRead.isAvailable(dxl_id, ADDR_PRESENT_POSITION, data_length_4byte):
                        raw_present_pos = groupSyncRead.getData(dxl_id, ADDR_PRESENT_POSITION, data_length_4byte)
                        present_pos = get_signed_position(raw_present_pos)
                        
                        # 허용 오차를 살짝 늘렸습니다 (15 -> 25)
                        if abs(present_pos - target_pulses[dxl_id]) > 25:
                            all_reached = False
                            break
                    else:
                        all_reached = False
                        break 
                
                if all_reached:
                    break 
                
                time.sleep(0.002) 
                
            # [추가] 현재 FSM 스테이지 계산 및 출력
            fsm_stage = (frame_idx // 30) + 1
            print(f"진행 상태: [Stage {fsm_stage}/4] [Frame {frame_idx+1:03d}/{total_frames}]", end='\r')
            
        print("\nCompleted one full walking cycle.")
        time.sleep(0.5)

except KeyboardInterrupt:
    print("\n\nWalking Interrupted by User.")
except Exception as e:
    print(f"\n\nAn error occurred: {e}")

# --- 6. 종료 처리 (안전성 강화) ---
print("모든 모터의 토크를 해제합니다...")
for dxl_id in DXL_IDS:
    # try-except로 개별 모터를 안전하게 끕니다. 하나가 에러나도 멈추지 않음.
    try:
        packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, 0)
        time.sleep(0.01) # 패킷 꼬임 방지 딜레이
    except Exception as e:
        print(f"ID {dxl_id} 토크 해제 실패: {e}")

portHandler.closePort()
print("프로그램 안전 종료됨.")