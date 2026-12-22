import av
import cv2
import os
import threading
import queue
import numpy as np


# 模块级 NV12 转换函数（供多线程/多进程调用，可被 pickle）
def bgr_to_nv12_bytes(bgr_frame):
    """将 BGR 图像 (H,W,3) 转为 NV12 字节流"""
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
                    self.get_nowait()  # 丢弃最旧帧
                except queue.Empty:
                    pass


class Camera:
    """高效模式：av.open 直接 MJPEG → NV12（需要摄像头良好支持 V4L2 MJPEG）"""
    def __init__(self, cam_type_state, stream_type, camera_id):
        try:
            camera_id = int(camera_id)
        except ValueError:
            pass

        self.cam_type_state = cam_type_state
        self.stream_type = stream_type
        self.cur_frame_id = 0

        self.container = av.open(camera_id)
        assert self.container.streams.video, f"无法打开摄像头 {camera_id}"
        self.video_stream = self.container.streams.video[0]
        self.W = self.video_stream.codec_context.width
        self.H = self.video_stream.codec_context.height

        # maxsize 增大到 20，防止瞬间抖动导致丢帧
        self.queue = DropQueue(maxsize=20)
        self.stop_event = threading.Event()
        self.read_thread = threading.Thread(target=self._reader_thread, daemon=True)
        self.read_thread.start()

    def _reader_thread(self):
        try:
            for frame in self.container.decode(self.video_stream):
                if self.stop_event.is_set():
                    break
                yuv_bytes = frame.reformat(format='nv12').to_ndarray().tobytes()
                self.queue.put(yuv_bytes)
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
    """稳定模式：cv2.VideoCapture 抓 MJPEG → BGR → av 转 NV12（兼容性最好）"""
    def __init__(self, cam_type_state, stream_type, camera_id):
        try:
            camera_id = int(camera_id)
        except ValueError:
            pass

        self.cap = cv2.VideoCapture(camera_id)
        if not self.cap.isOpened():
            raise IOError(f"无法打开摄像头设备 {camera_id}")

        # 优先设置 MJPG 格式 + 高分辨率
        self._configure_camera_format("MJPG")
        actual_format = self._get_current_format()
        print(f"数据格式: {actual_format}")

        self.fps = self.cap.get(cv2.CAP_PROP_FPS)
        print(f"摄像头 FPS: {self.fps}")

        self.W = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        self.H = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        self.cur_frame_id = 0
        self.cam_type_state = cam_type_state
        self.stream_type = stream_type
        self.current_format = actual_format

        # maxsize 增大到 20
        self.queue = DropQueue(maxsize=20)
        self.stop_event = threading.Event()
        self.read_thread = threading.Thread(target=self._reader_thread, daemon=True)
        self.read_thread.start()

    def _configure_camera_format(self, target_fourcc):
        fourcc = cv2.VideoWriter_fourcc(*target_fourcc)
        self.cap.set(cv2.CAP_PROP_FOURCC, fourcc)
        # 再次设置以确保生效
        self.cap.set(cv2.CAP_PROP_FOURCC, fourcc)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
        self.cap.set(cv2.CAP_PROP_FPS, 20)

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
                    if frame.shape != (self.H, self.W, 3):
                        print(f"警告: MJPG 解码后帧形状异常 {frame.shape}，跳过")
                        continue

                # 使用模块级函数转换（单线程足够快）
                yuv_bytes = bgr_to_nv12_bytes(frame)
                self.queue.put(yuv_bytes)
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
