import io, threading, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs
import serial
from picamera2 import Picamera2
from picamera2.encoders import MJPEGEncoder, Quality
from picamera2.outputs import FileOutput

ser = serial.Serial("/dev/serial0", 9600, timeout=0.2)
ser_lock = threading.Lock()

class StreamOut(io.BufferedIOBase):
    def __init__(self):
        self.frame = None
        self.cond = threading.Condition()
    def write(self, buf):
        with self.cond:
            self.frame = buf
            self.cond.notify_all()
        return len(buf)

out = StreamOut()

class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        p = urlparse(self.path)
        if p.path == "/video":
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=FRAME")
            self.end_headers()
            try:
                while True:
                    with out.cond:
                        out.cond.wait()
                        f = out.frame
                    hdr = f"--FRAME\r\nContent-Type: image/jpeg\r\nContent-Length: {len(f)}\r\n\r\n".encode()
                    self.wfile.write(hdr + f + b"\r\n")
            except (BrokenPipeError, ConnectionResetError):
                pass
        elif p.path == "/cmd":
            cmd = parse_qs(p.query).get("data", [""])[0].strip()
            reply = "OK"
            if cmd:
                with ser_lock:
                    ser.reset_input_buffer()
                    ser.write((cmd + "\n").encode())
                    if cmd == "GET STATUS" or cmd.startswith("SET"):
                        time.sleep(0.15)
                        rx = ser.read_all().decode(errors="ignore").strip()
                        reply = rx if rx else "NO_REPLY"
                print(f"[UART TX] {cmd} | [RX] {reply}")
            body = reply.encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/plain")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        else:
            html = b"<html><body style='margin:0;background:#111;text-align:center'><img src='/video' style='max-width:100%'/></body></html>"
            self.send_response(200)
            self.send_header("Content-Type", "text/html")
            self.send_header("Content-Length", str(len(html)))
            self.end_headers()
            self.wfile.write(html)
    def log_message(self, *args):
        return

tuning = Picamera2.load_tuning_file("imx219_noir.json")
cam = Picamera2(tuning=tuning)
cam.configure(cam.create_video_configuration(
    main={"size": (800, 600), "format": "YUV420"},
    sensor={"output_size": (1640, 1232)}
))
cam.start_recording(MJPEGEncoder(), FileOutput(out), quality=Quality.HIGH)
cam.set_controls({
    "AeEnable": True,
    "ExposureValue": -0.4,  # Tăng từ -1.2 lên -0.4 (vẫn hơi tối thì thử 0.0)
    "Brightness": 0.05,     # Nhích nhẹ độ sáng
    "Contrast": 1.1,
    "Sharpness": 1.8,
    "Saturation": 1.1
})
print("==> PI BRIDGE READY! Video: http://192.168.1.166:8000/video")
try:
    ThreadingHTTPServer(("0.0.0.0", 8000), Handler).serve_forever()
cd ~/SIC2026-Smart-Traffic-YOLO26n
cat << 'EOF' > edge_ai/pi_bridge.py
import io, threading, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs
import serial
from picamera2 import Picamera2
from picamera2.encoders import MJPEGEncoder, Quality
from picamera2.outputs import FileOutput

ser = serial.Serial("/dev/serial0", 9600, timeout=0.2)
ser_lock = threading.Lock()

class StreamOut(io.BufferedIOBase):
    def __init__(self):
        self.frame = None
        self.cond = threading.Condition()
    def write(self, buf):
        with self.cond:
            self.frame = buf
            self.cond.notify_all()
        return len(buf)

out = StreamOut()

class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        p = urlparse(self.path)
        if p.path == "/video":
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=FRAME")
            self.end_headers()
            try:
                while True:
                    with out.cond:
                        out.cond.wait()
                        f = out.frame
                    hdr = f"--FRAME\r\nContent-Type: image/jpeg\r\nContent-Length: {len(f)}\r\n\r\n".encode()
                    self.wfile.write(hdr + f + b"\r\n")
            except (BrokenPipeError, ConnectionResetError):
                pass
        elif p.path == "/cmd":
            cmd = parse_qs(p.query).get("data", [""])[0].strip()
            reply = "OK"
            if cmd:
                with ser_lock:
                    ser.reset_input_buffer()
                    ser.write((cmd + "\n").encode())
                    if cmd == "GET STATUS" or cmd.startswith("SET"):
                        time.sleep(0.15)
                        rx = ser.read_all().decode(errors="ignore").strip()
                        reply = rx if rx else "NO_REPLY"
                print(f"[UART TX] {cmd} | [RX] {reply}")
            body = reply.encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/plain")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        else:
            html = b"<html><body style='margin:0;background:#111;text-align:center'><img src='/video' style='max-width:100%'/></body></html>"
            self.send_response(200)
            self.send_header("Content-Type", "text/html")
            self.send_header("Content-Length", str(len(html)))
            self.end_headers()
            self.wfile.write(html)
    def log_message(self, *args):
        return

tuning = Picamera2.load_tuning_file("imx219_noir.json")
cam = Picamera2(tuning=tuning)
cam.configure(cam.create_video_configuration(
    main={"size": (800, 600), "format": "YUV420"},
    sensor={"output_size": (1640, 1232)}
))
cam.start_recording(MJPEGEncoder(), FileOutput(out), quality=Quality.HIGH)
cam.set_controls({
    "AeEnable": True,
    "ExposureValue": -0.4,  # Tăng từ -1.2 lên -0.4 (vẫn hơi tối thì thử 0.0)
    "Brightness": 0.05,     # Nhích nhẹ độ sáng
    "Contrast": 1.1,
    "Sharpness": 1.8,
    "Saturation": 1.1
})
print("==> PI BRIDGE READY! Video: http://192.168.1.166:8000/video")
try:
    ThreadingHTTPServer(("0.0.0.0", 8000), Handler).serve_forever()
except KeyboardInterrupt:
    pass
finally:
    cam.stop_recording()
    ser.close()
