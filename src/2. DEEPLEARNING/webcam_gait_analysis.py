import os
import cv2
import torch
import torch.nn as nn
import torch.nn.functional as F
import numpy as np
import json
from collections import deque
from ultralytics import YOLO
from datetime import datetime

# ==========================================
# 1. 환경 설정 및 질환 목록
# ==========================================
BASE_DIR = '/home/jhs/Project/2nd_project/GAVD-main'

# 프로그램 종료 시 저장될 JSON 파일명 (실행 시간 기준 생성)
timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
OUTPUT_JSON = os.path.join(BASE_DIR, f'webcam_gait_analysis_{timestamp}.json')

TARGET_DISEASES = ['normal', 'parkinsons', 'stroke', 'antalgic', 'myopathic', 'abnormal']
WINDOW_SIZE = 30
DEVICE = torch.device('cuda' if torch.cuda.is_available() else 'cpu')

# ==========================================
# 2. LSTM 모델 구조 
# ==========================================
class GaitLSTM(nn.Module):
    def __init__(self, input_dim=34, hidden_dim=128, num_layers=2, num_classes=2):
        super(GaitLSTM, self).__init__()
        self.lstm = nn.LSTM(input_dim, hidden_dim, num_layers, batch_first=True, dropout=0.2)
        self.fc1 = nn.Linear(hidden_dim, 64)
        self.relu = nn.ReLU()
        self.dropout = nn.Dropout(0.3)
        self.fc2 = nn.Linear(64, num_classes)

    def forward(self, x):
        out, _ = self.lstm(x)
        out = out[:, -1, :] 
        out = self.relu(self.fc1(out))
        out = self.dropout(out)
        out = self.fc2(out)
        return out

# ==========================================
# 3. 모델 로드 (YOLO + 6 LSTM Specialists)
# ==========================================
print("🧠 모델 로딩 중...")
models = {}
for disease in TARGET_DISEASES:
    model_path = os.path.join(BASE_DIR, f'model_{disease}.pth')
    model = GaitLSTM(num_classes=2).to(DEVICE)
    model.load_state_dict(torch.load(model_path, map_location=DEVICE))
    model.eval()
    models[disease.upper()] = model

yolo_model = YOLO('yolov8n-pose.pt')
yolo_model.to(DEVICE)

# ==========================================
# 4. 웹캠 초기화 및 실시간 추론
# ==========================================
# 0번 디바이스(기본 웹캠) 연결
cap = cv2.VideoCapture(0)

if not cap.isOpened():
    print("❌ 웹캠을 열 수 없습니다. 카메라 연결 상태를 확인해 주세요.")
    exit()

width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
fps = cap.get(cv2.CAP_PROP_FPS)
if fps == 0.0 or fps < 10: 
    fps = 30.0 # 웹캠 FPS를 정상적으로 불러오지 못할 경우 기본값 세팅

panel_width = max(300, int(width * 0.45))
sequence_buffer = deque(maxlen=WINDOW_SIZE)

history_probs = {disease.upper(): [] for disease in TARGET_DISEASES}
current_probs = {disease.upper(): 0.0 for disease in TARGET_DISEASES}

print(f"🎥 실시간 웹캠 분석 시작 (해상도: {width}x{height})")
print("⚠️ 측정을 종료하고 결과를 저장하려면 화면을 클릭한 후 키보드 'q'를 누르세요.")

while True:
    ret, frame = cap.read()
    if not ret: 
        print("❌ 웹캠에서 프레임을 읽어올 수 없습니다.")
        break
    
    results = yolo_model(frame, verbose=False)
    annotated_frame = results[0].plot()
    
    norm_keypoints = [0.0] * 34
    
    # 사람이 화면에 인식되었을 때만 데이터 수집
    if len(results[0].boxes) > 0:
        keypoints = results[0].keypoints.data[0].cpu().numpy()
        conf_l_hip, conf_r_hip = keypoints[11][2], keypoints[12][2]
        
        if conf_l_hip > 0.5 and conf_r_hip > 0.5:
            pelvis_x = (keypoints[11][0] + keypoints[12][0]) / 2.0
            pelvis_y = (keypoints[11][1] + keypoints[12][1]) / 2.0
        else:
            pelvis_x, pelvis_y = width / 2.0, height / 2.0
            
        idx = 0
        for kp in keypoints:
            x, y, conf = kp
            if conf > 0.3:
                norm_keypoints[idx] = (x - pelvis_x) / width
                norm_keypoints[idx+1] = (y - pelvis_y) / height
            idx += 2
            
        sequence_buffer.append(norm_keypoints)
    else:
        # 사람이 없으면 버퍼 초기화
        sequence_buffer.clear()
        current_probs = {disease.upper(): 0.0 for disease in TARGET_DISEASES}
    
    # 30프레임마다 추론 및 100% 정규화
    if len(sequence_buffer) == WINDOW_SIZE:
        input_tensor = torch.tensor([list(sequence_buffer)], dtype=torch.float32).to(DEVICE)
        
        raw_probs = {}
        with torch.no_grad():
            for disease_name, model in models.items():
                outputs = model(input_tensor)
                prob = F.softmax(outputs, dim=1)[0][1].item()
                raw_probs[disease_name] = prob
        
        total_raw_prob = sum(raw_probs.values())
        for disease_name, raw_prob in raw_probs.items():
            normalized_prob = (raw_prob / total_raw_prob) * 100 if total_raw_prob > 0 else 0.0
            current_probs[disease_name] = normalized_prob
            history_probs[disease_name].append(normalized_prob)

    # ------------------------------------------
    # 🎨 사이드 패널 동적 생성
    # ------------------------------------------
    dashboard = np.zeros((height, panel_width, 3), dtype=np.uint8)
    
    base_scale = height / 720.0 
    title_font_scale = max(0.5, 0.9 * base_scale)
    main_font_scale = max(0.4, 0.65 * base_scale)
    sub_font_scale = max(0.3, 0.45 * base_scale)
    step_y = int(height / 7.5) 
    
    y_offset = int(step_y * 0.8)
    cv2.putText(dashboard, "Live Gait Analysis", (20, y_offset), cv2.FONT_HERSHEY_SIMPLEX, title_font_scale, (255, 255, 255), 2)
    y_offset += int(10 * base_scale)
    cv2.line(dashboard, (20, y_offset), (panel_width - 20, y_offset), (255, 255, 255), 1)
    
    for disease, prob in current_probs.items():
        y_offset += step_y
        avg_prob = sum(history_probs[disease]) / len(history_probs[disease]) if history_probs[disease] else 0.0
        max_disease = max(current_probs, key=current_probs.get) if any(current_probs.values()) else None
        
        color = (0, 50, 255) if disease == max_disease and prob > 50 else (0, 255, 0)
        thickness = max(1, int(2 * base_scale)) if disease == max_disease and prob > 50 else max(1, int(1.5 * base_scale))
        
        cv2.putText(dashboard, f"{disease}: {prob:>5.1f}%", (20, y_offset - int(15 * base_scale)), cv2.FONT_HERSHEY_SIMPLEX, main_font_scale, color, thickness)
        cv2.putText(dashboard, f"Avg: {avg_prob:>5.1f}%", (20, y_offset), cv2.FONT_HERSHEY_SIMPLEX, sub_font_scale, (200, 200, 200), 1)
        
    final_frame = np.hstack((annotated_frame, dashboard))
    
    # 실시간 화면 출력
    cv2.imshow('Real-time Gait Analysis (Press "q" to quit)', final_frame)
    
    # 'q' 키를 누르면 루프 종료
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

# 자원 해제
cap.release()
cv2.destroyAllWindows()

# ==========================================
# 5. 최종 진단 결과 JSON 파일 출력
# ==========================================
total_valid_frames = len(history_probs['NORMAL']) * 30
final_results = {
    "Measurement_Time": timestamp,
    "Source": "Webcam",
    "Total_Valid_Frames_Analyzed": total_valid_frames, 
    "Diagnosis_Average": {}
}

if total_valid_frames > 0:
    for disease, probs in history_probs.items():
        final_avg = round(sum(probs) / len(probs), 2) if probs else 0.0
        final_results["Diagnosis_Average"][disease] = final_avg

    primary_diagnosis = max(final_results["Diagnosis_Average"], key=final_results["Diagnosis_Average"].get)
    final_results["Primary_Diagnosis"] = primary_diagnosis
else:
    final_results["Primary_Diagnosis"] = "INSUFFICIENT_DATA"

with open(OUTPUT_JSON, 'w', encoding='utf-8') as f:
    json.dump(final_results, f, indent=4)

print(f"\n🎉 실시간 분석이 종료되었습니다!")
print(f"📄 측정 결과 JSON 저장 완료: {OUTPUT_JSON}")