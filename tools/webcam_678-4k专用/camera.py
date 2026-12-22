import av
import cv2
import os
import threading
import queue
import numpy as np

cv2.setNumThreads(4)

# ==================== 动态裁剪配置（方案A）====================
# 原生焦距（可通过环境变量覆盖）
ROAD_RAW_FX = float(os.getenv("ROAD_FOCAL_RAW", "4000.0"))   # 长焦原生焦距
WIDE_RAW_FX = float(os.getenv("WIDE_FOCAL_RAW", "850.0"))    # 广角原生焦距
# 固定输出内参（裁剪后缩放至 1928×1208）
FIXED_ROAD_FX = 2648.0
FIXED_WIDE_FX = 567.0
OUT_W = 1928
OUT_H = 1208
FPS = 20
# ============================================================

def get_camera_config(cam_type):
    """
    获取摄像头配置（宽、高、FPS），支持短命名环境变量。
    优先级：短命名 > 长命名 > 默认值
    短命名映射：
        ROAD_CAM_WIDTH   → roadCameraState
        WIDE_CAM_WIDTH   → wideRoadCameraState
        DRIVER_CAM_WIDTH → driverCameraState
    """
    defaults = {
        "roadCameraState": (1920, 1080, 20),
        "driverCameraState": (1920, 1080, 20),
        "wideRoadCameraState": (1920, 1080, 20),
    }
    default_w, default_h, default_fps = defaults.get(cam_type, (1920, 1080, 20))

    short_map = {
        "roadCameraState": "ROAD",
        "wideRoadCameraState": "WIDE",
        "driverCameraState": "DRIVER",
    }
    short = short_map.get(cam_type, cam_type.upper())

    w = int(os.getenv(f"{short}_CAM_WIDTH",
                      os.getenv(f"{short}_WIDTH",
                                os.getenv(f"{cam_type.upper()}_WIDTH", default_w))))
    h = int(os.getenv(f"{short}_CAM_HEIGHT",
                      os.getenv(f"{short}_HEIGHT",
                                os.getenv(f"{cam_type.upper()}_HEIGHT", default_h))))
    fps = int(os.getenv(f"{short}_CAM_FPS",
                        os.getenv(f"{short}_FPS",
                                  os.getenv(f"{cam_type.upper()}_FPS", default_fps))))
    return w, h, fps

def crop_resize_bgr(bgr, cam_type='road', dst=None):
    """
    动态裁剪+缩放，保证等效焦距固定为 FIXED_ROAD_FX 或 FIXED_WIDE_FX
    """
    h, w = bgr.shape[:2]
    if cam_type in ('wide_road', 'wide', 'ecam'):
        raw_fx = WIDE_RAW_FX
        fixed_fx = FIXED_WIDE_FX
    else:
        raw_fx = ROAD_RAW_FX
        fixed_fx = FIXED_ROAD_FX

    # 计算裁剪宽度：保持等效焦距 = fixed_fx
    crop_w = int(raw_fx * OUT_W / fixed_fx)
    # 保持裁剪比例与输出比例一致（1.596）
    crop_h = int(crop_w * OUT_H / OUT_W)
    # 限制不超过原图尺寸（防止越界）
    crop_w = min(crop_w, w)
    crop_h = min(crop_h, h)
    # 居中裁剪
    cx = (w - crop_w) // 2
    cy = (h - crop_h) // 2
    cropped = bgr[cy:cy + crop_h, cx:cx + crop_w]

    if dst is not None:
        cv2.resize(cropped, (OUT_W, OUT_H), dst=dst, interpolation=cv2.INTER_LINEAR)
        return dst
    else:
        return cv2.resize(cropped, (OUT_W, OUT_H), interpolation=cv2.INTER_LINEAR)


# 模块级 NV12 转换函数
def bgr_to_nv12_bytes(bgr_frame):
    frame = av.VideoFrame.from_ndarray(bgr_frame, format='bgr24')
    return frame.reformat(format='nv12').to_ndarray().tobytes()


class DropQueue(queue.Queue):
    """队列满时自动丢弃最旧帧，不阻塞生产者"""
    def put(self, item, block=True, timeout=None):
        while True:
            try:
                super().put(item, block=False)
                break
            except queue.Full:
                try:
                    self.get_nowait()
                except queue.Empty:
                    pass


class Camera:
    """高效模式：av.open 直接 MJPEG → BGR → crop/resize → NV12"""
    def __init__(self, cam_type_state, stream_type, camera_id):
        try:
            camera_id = int(camera_id)
        except ValueError:
            pass
        self.cam_type_state = cam_type_state
        self.stream_type = stream_type
        self.cur_frame_id = 0

        # 获取请求分辨率（从环境变量或默认值）
        req_w, req_h, req_fps = get_camera_config(cam_type_state)
        # 打开摄像头，使用请求的分辨率
        self.container = av.open(camera_id, format='v4l2', options={
            'input_format': 'mjpeg',
            'video_size': f'{req_w}x{req_h}',
            'framerate': str(req_fps),
        })
        assert self.container.streams.video, f"无法打开摄像头 {camera_id}"
        self.video_stream = self.container.streams.video[0]
        self.src_W = self.video_stream.codec_context.width
        self.src_H = self.video_stream.codec_context.height
        # 输出分辨率固定
        self.W = OUT_W
        self.H = OUT_H

        print(f"Camera [{cam_type_state}] {self.src_W}x{self.src_H} -> {self.W}x{self.H}")

        self.queue = DropQueue(maxsize=20)
        self.stop_event = threading.Event()
        self.frame_count = 0
        self.bgr_buffer = np.empty((OUT_H, OUT_W, 3), dtype=np.uint8)
        self.read_thread = threading.Thread(target=self._reader_thread, daemon=True)
        self.read_thread.start()

    def _reader_thread(self):
        try:
            for frame in self.container.decode(self.video_stream):
                if self.stop_event.is_set():
                    break
                bgr = frame.to_ndarray(format='bgr24')
                bgr = crop_resize_bgr(bgr, self.cam_type_state, dst=self.bgr_buffer)
                yuv_bytes = bgr_to_nv12_bytes(bgr)
                self.queue.put(yuv_bytes)
                self.frame_count += 1
        except Exception as e:
            print(f"Camera reader 线程出错: {e}")
        finally:
            self.container.close()

    def read_frames(self):
        while not self.stop_event.is_set() or not self.queue.empty():
            try:
                yuv_bytes = self.queue.get(timeout=0.1)
                yield yuv_bytes
            except queue.Empty:
                continue

    def close(self):
        self.stop_event.set()
        if self.read_thread.is_alive():
            self.read_thread.join(timeout=1)

    def __del__(self):
        self.close()


class CameraMJPG:
    """稳定模式：cv2.VideoCapture 抓 MJPEG → BGR → crop/resize → av 转 NV12"""
    def __init__(self, cam_type_state, stream_type, camera_id):
        try:
            camera_id = int(camera_id)
        except ValueError:
            pass
        self.cap = cv2.VideoCapture(camera_id, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            raise IOError(f"无法打开摄像头设备 {camera_id}")

        self.cam_type_state = cam_type_state
        self.stream_type = stream_type

        # 优先设置 MJPG 格式 + 分辨率（从环境变量获取）
        self._configure_camera_format("MJPG")
        actual_format = self._get_current_format()
        print(f"数据格式: {actual_format}")
        self.fps = self.cap.get(cv2.CAP_PROP_FPS)
        print(f"摄像头 FPS: {self.fps}")
        self.src_W = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        self.src_H = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        self.W = OUT_W
        self.H = OUT_H
        self.cur_frame_id = 0
        self.current_format = actual_format

        print(f"CameraMJPG [{cam_type_state}] {self.src_W}x{self.src_H} -> {self.W}x{self.H}")

        self.queue = DropQueue(maxsize=20)
        self.stop_event = threading.Event()
        self.frame_count = 0
        self.bgr_buffer = np.empty((OUT_H, OUT_W, 3), dtype=np.uint8)
        self.read_thread = threading.Thread(target=self._reader_thread, daemon=True)
        self.read_thread.start()

    def _configure_camera_format(self, target_fourcc):
        fourcc = cv2.VideoWriter_fourcc(*target_fourcc)
        self.cap.set(cv2.CAP_PROP_FOURCC, fourcc)
        self.cap.set(cv2.CAP_PROP_FOURCC, fourcc)

        # 获取请求分辨率（从环境变量或默认值）
        req_w, req_h, req_fps = get_camera_config(self.cam_type_state)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, req_w)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, req_h)
        self.cap.set(cv2.CAP_PROP_FPS, req_fps)

    def _get_current_format(self):
        fourcc_code = int(self.cap.get(cv2.CAP_PROP_FOURCC))
        return ''.join([chr((fourcc_code >> 8 * i) & 0xFF) for i in range(4)])

    def _reader_thread(self):
        try:
            while not self.stop_event.is_set():
                ret, frame = self.cap.read()
                if not ret:
                    print("CameraMJPG: 读取帧失败，退出读取线程")
                    break
                if self.current_format == "MJPG":
                    if frame.ndim != 3 or frame.shape[2] != 3:
                        print(f"警告: MJPG 解码后帧形状异常 {frame.shape}，跳过")
                        continue
                frame = crop_resize_bgr(frame, self.cam_type_state, dst=self.bgr_buffer)
                yuv_bytes = bgr_to_nv12_bytes(frame)
                self.queue.put(yuv_bytes)
                self.frame_count += 1
        except Exception as e:
            print(f"CameraMJPG reader 线程出错: {e}")
        finally:
            self.cap.release()

    def read_frames(self):
        while not self.stop_event.is_set() or not self.queue.empty():
            try:
                yuv_bytes = self.queue.get(timeout=0.1)
                yield yuv_bytes
            except queue.Empty:
                continue

    def close(self):
        self.stop_event.set()
        if self.read_thread.is_alive():
            self.read_thread.join(timeout=1)

    def __del__(self):
        self.close()