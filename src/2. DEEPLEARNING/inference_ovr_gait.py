import os
import cv2
import torch
import torch.nn as nn
import torch.nn.functional as F
import numpy as np
import json
from collections import deque
from ultralytics import YOLO
import yt_dlp

# ==========================================
# 1. 환경 설정 및 질환 목록
# ==========================================
BASE_DIR = '/home/jhs/Project/2nd_project/GAVD-main'
OUTPUT_VIDEO = os.path.join(BASE_DIR, 'final_ovr_inference_result.mp4')
OUTPUT_JSON = os.path.join(BASE_DIR, 'final_gait_analysis.json')
VIDEO_URL = 'https://www.youtube.com/shorts/pfpI5cPGExU'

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
# 3. 모델 로드 및 유튜브 다운로드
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

temp_video_path = os.path.join(BASE_DIR, 'temp_inference_video.mp4')
if os.path.exists(temp_video_path):
    os.remove(temp_video_path)

print(f"📥 영상 다운로드 중... ({VIDEO_URL})")
ydl_opts = {
    'format': 'best',
    'outtmpl': temp_video_path,
    'quiet': True,
    'nocheckcertificate': True,
    'extractor_args': {'youtube': {'player_client': ['android', 'web']}}
}
with yt_dlp.YoutubeDL(ydl_opts) as ydl:
    ydl.download([VIDEO_URL])

# ==========================================
# 4. 실시간 추론 및 사이드 패널 렌더링
# ==========================================
cap = cv2.VideoCapture(temp_video_path)
width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
fps = int(cap.get(cv2.CAP_PROP_FPS))

# 우측에 붙일 대시보드 패널 너비 설정 (화면 비율에 맞춰 유동적 조절)
panel_width = max(350, int(width * 0.45))
final_width = width + panel_width

fourcc = cv2.VideoWriter_fourcc(*'mp4v')
out = cv2.VideoWriter(OUTPUT_VIDEO, fourcc, fps, (final_width, height))
sequence_buffer = deque(maxlen=WINDOW_SIZE)

history_probs = {disease.upper(): [] for disease in TARGET_DISEASES}
current_probs = {disease.upper(): 0.0 for disease in TARGET_DISEASES}

print(f"🎥 분석 시작 (원본: {width}x{height} -> 확장: {final_width}x{height})")

while cap.isOpened():
    ret, frame = cap.read()
    if not ret: break
    
    results = yolo_model(frame, verbose=False)
    annotated_frame = results[0].plot()
    
    # YOLO 스켈레톤 추출 이후 로직 수정
    norm_keypoints = [0.0] * 34
    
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
            
        # 🚨 사람이 정상적으로 인식되었을 때만 버퍼에 추가
        sequence_buffer.append(norm_keypoints)
        
    else:
        # 🚨 사람이 화면에 없으면 모아두던 버퍼를 초기화하고 화면 수치를 모두 0으로 리셋
        sequence_buffer.clear()
        current_probs = {disease.upper(): 0.0 for disease in TARGET_DISEASES}
        
      
    # 30프레임마다 추론 및 100% 정규화
    if len(sequence_buffer) == WINDOW_SIZE:
        input_tensor = torch.tensor([list(sequence_buffer)], dtype=torch.float32).to(DEVICE)
        
        raw_probs = {}
        with torch.no_grad():
            for disease_name, model in models.items():
                outputs = model(input_tensor)
                # 이진 분류 모델의 원시 확률값 추출
                prob = F.softmax(outputs, dim=1)[0][1].item()
                raw_probs[disease_name] = prob
        
        # 🔥 합산 100%가 되도록 상대적 비율(Normalization) 계산
        total_raw_prob = sum(raw_probs.values())
        
        for disease_name, raw_prob in raw_probs.items():
            if total_raw_prob > 0:
                normalized_prob = (raw_prob / total_raw_prob) * 100
            else:
                normalized_prob = 0.0
                
            current_probs[disease_name] = normalized_prob
            history_probs[disease_name].append(normalized_prob)

    # ------------------------------------------
    # 🎨 사이드 패널 동적 생성 (글자 짤림 완벽 방지)
    # ------------------------------------------
    dashboard = np.zeros((height, panel_width, 3), dtype=np.uint8)
    
    # 화면 높이(height)를 기준으로 글자 크기와 간격을 자동 조절
    base_scale = height / 720.0 
    title_font_scale = max(0.5, 0.9 * base_scale)
    main_font_scale = max(0.4, 0.65 * base_scale)
    sub_font_scale = max(0.3, 0.45 * base_scale)
    
    # 7.5칸으로 화면 세로 공평 분할
    step_y = int(height / 7.5) 
    
    y_offset = int(step_y * 0.8)
    cv2.putText(dashboard, "Gait Analysis", (20, y_offset), cv2.FONT_HERSHEY_SIMPLEX, title_font_scale, (255, 255, 255), 2)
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
    out.write(final_frame)

cap.release()
out.release()

# ==========================================
# 5. 최종 진단 결과 JSON 파일 출력
# ==========================================
final_results = {"Video_URL": VIDEO_URL, "Total_Frames_Analyzed": len(history_probs['NORMAL']) * 30, "Diagnosis_Average": {}}

for disease, probs in history_probs.items():
    final_avg = round(sum(probs) / len(probs), 2) if probs else 0.0
    final_results["Diagnosis_Average"][disease] = final_avg

primary_diagnosis = max(final_results["Diagnosis_Average"], key=final_results["Diagnosis_Average"].get) if final_results["Diagnosis_Average"] else "UNKNOWN"
final_results["Primary_Diagnosis"] = primary_diagnosis

with open(OUTPUT_JSON, 'w', encoding='utf-8') as f:
    json.dump(final_results, f, indent=4)

print(f"\n🎉 분석 완료!")
print(f"▶️ 영상 결과물: {OUTPUT_VIDEO}")
print(f"📄 JSON 결과물: {OUTPUT_JSON}")
print(f"🩺 최종 진단(Primary): {primary_diagnosis} ({final_results['Diagnosis_Average'].get(primary_diagnosis, 0.0)}%)")