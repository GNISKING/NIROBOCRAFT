import cv2
import numpy as np
import math
from collections import deque
from pymodbus.client import ModbusTcpClient
from pymodbus.payload import BinaryPayloadBuilder
from pymodbus.constants import Endian
from SUB2_Send_TO_Robot import pixel_to_robot
from ultralytics import YOLO

# YOLO 모델
model = YOLO("best.pt")

# 관심 클래스 (각도 필요)
angle_classes = ["Li-ion battery", "AA batteries"]

# 각도 버퍼 (최근 10프레임 평균)
angle_buffer = deque(maxlen=10)

# Modbus 클라이언트
client = ModbusTcpClient('192.168.213.74', port=502)

# 카메라
cap = cv2.VideoCapture(2)
print("🔄 카메라 ON. 모든 클래스 ROI 표시. (139=1 신호 시 UR에 좌표 전송)")

last_block = None

def get_orientation(contour):
    """PCA 기반으로 contour 각도 계산 (라디안 반환)"""
    data_pts = np.array(contour, dtype=np.float64).reshape(-1, 2)
    mean, eigenvectors = cv2.PCACompute(data_pts, mean=None)
    vx, vy = eigenvectors[0]
    return math.atan2(vy, vx)

while True:
    ret, frame = cap.read()
    if not ret:
        break

    display_frame = frame.copy()
    results = model.predict(source=frame, conf=0.5, imgsz=640, device="cpu", verbose=False)

    # ROI 탐지
    for r in results:
        for b in r.boxes:
            x1, y1, x2, y2 = map(int, b.xyxy[0])
            class_id = int(b.cls[0])
            class_name = model.names[class_id]
            conf = float(b.conf[0])
            label = f"{class_name} {conf:.2f}"

            # ROI 박스 항상 표시
            cv2.rectangle(display_frame, (x1, y1), (x2, y2), (0, 255, 255), 2)
            cv2.putText(display_frame, label, (x1, y1 - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 2)

            # 박스 중심 (빨간 점은 항상 YOLO 중심)
            cx = int((x1 + x2) / 2)
            cy = int((y1 + y2) / 2)
            angle_rad = 0.0

            # Li-ion / AA → PCA로 각도만 계산
            if class_name in angle_classes:
                roi = frame[y1:y2, x1:x2]
                gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
                _, thresh = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
                contours, _ = cv2.findContours(thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                if contours:
                    c = max(contours, key=cv2.contourArea)
                    angle_rad = get_orientation(c)

            # === 이동평균 필터 적용 ===
            angle_buffer.append(angle_rad)
            smoothed_angle = sum(angle_buffer) / len(angle_buffer)

            # 시각화
            cv2.circle(display_frame, (cx, cy), 5, (0, 0, 255), -1)  # 중심
            cv2.putText(display_frame, f"{math.degrees(smoothed_angle):.1f} deg",
                        (cx + 10, cy), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 0), 2)

            # 픽셀 → 로봇 좌표 변환
            rx, ry = pixel_to_robot(cx, cy)

            # 최신 객체 저장 (UR 전송용)
            last_block = (rx, ry, smoothed_angle, class_id, class_name)

    # ---- UR 신호 확인 ----
    try:
        rr = client.read_holding_registers(address=139, count=1)  # UR에서 139번 레지스터 읽기
        if rr.isError():
            print("⚠️ Modbus 읽기 실패")
        else:
            trig = rr.registers[0]
            if trig == 1 and last_block is not None:
                rx, ry, smoothed_angle, class_id, class_name = last_block

                builder = BinaryPayloadBuilder(byteorder=Endian.BIG, wordorder=Endian.BIG)
                builder.add_16bit_int(int(rx * 1000) + 1000)
                builder.add_16bit_int(int(ry * 1000) + 1000)
                builder.add_16bit_int(int(smoothed_angle * 1000))
                client.write_registers(128, builder.to_registers())
                client.write_register(138, class_id)
                client.write_register(139, 0)

                print(f"✅ Sent {class_name} → UR({rx:.3f},{ry:.3f}), θ={math.degrees(smoothed_angle):.1f}°")
    except Exception as e:
        print("❌ Modbus 통신 오류:", e)

    cv2.imshow("YOLO + PCA (All Classes + Smoothed Angle)", display_frame)
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

cap.release()
client.close()
cv2.destroyAllWindows()
