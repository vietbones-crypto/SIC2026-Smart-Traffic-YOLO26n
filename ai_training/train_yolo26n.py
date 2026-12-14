from ultralytics import YOLO

# 1. Khoi tao mo hinh YOLO26n (Transfer Learning)
model = YOLO("yolo26n.pt")

# 2. Huan luyen tren bo du lieu traffic-yolo v4
model.train(
    data="../dataset/data.yaml",
    epochs=100,
    imgsz=640,
    batch=16,
    name="traffic_yolo26n_v4"
)

# 3. Xuat mo hinh sang dinh dang NCNN chay bien tren Raspberry Pi 4
best_model = YOLO("runs/detect/traffic_yolo26n_v4/weights/best.pt")
best_model.export(format="ncnn")
