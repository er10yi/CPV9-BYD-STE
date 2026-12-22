#!/usr/bin/env python3
import threading
import os
import queue
import time
from collections import namedtuple

from msgq.visionipc import VisionIpcServer, VisionStreamType
from cereal import messaging

# 默认使用 CameraMJPG（兼容性最好），设 USE_CAMERA_CLASS=1 切换为 Camera
USE_CAMERA_CLASS = os.getenv("USE_CAMERA_CLASS") == "1"
if USE_CAMERA_CLASS:
    from openpilot.tools.webcam.camera import Camera as CameraCls, DropQueue
else:
    from openpilot.tools.webcam.camera import CameraMJPG as CameraCls, DropQueue

from openpilot.common.realtime import Ratekeeper
from openpilot.common.params import Params

WIDE_CAM = os.getenv("WIDE_CAM")
NO_DM = os.getenv("NO_DM") is not None

CameraType = namedtuple("CameraType", ["msg_name", "stream_type", "cam_id"])
CAMERAS = [
    CameraType("roadCameraState", VisionStreamType.VISION_STREAM_ROAD, os.getenv("ROAD_CAM", "0")),
]
if not NO_DM:
    CAMERAS.append(CameraType("driverCameraState", VisionStreamType.VISION_STREAM_DRIVER, os.getenv("DRIVER_CAM", "2")))
if WIDE_CAM:
    CAMERAS.append(CameraType("wideRoadCameraState", VisionStreamType.VISION_STREAM_WIDE_ROAD, WIDE_CAM))


class Camerad:
    def __init__(self):
        self.pm = messaging.PubMaster([c.msg_name for c in CAMERAS])
        self.vipc_server = VisionIpcServer("camerad")

        use_campath = os.getenv("USE_CAMPATH") == "1"
        self.cameras = []
        self.frame_queues = {}

        for c in CAMERAS:
            if use_campath:
                cam_device = c.cam_id if c.cam_id.startswith('/') else f"/dev/v4l/by-path/{c.cam_id}"
            else:
                cam_device = f"/dev/video{c.cam_id}"

            print(f"打开 {c.msg_name} 于 {cam_device} (类: {CameraCls.__name__})")
            cam = CameraCls(c.msg_name, c.stream_type, cam_device)
            self.cameras.append(cam)
            self.vipc_server.create_buffers(c.stream_type, 20, cam.W, cam.H)

            self.frame_queues[c.msg_name] = DropQueue(maxsize=20)

        self.vipc_server.start_listener()

    def _send_yuv(self, yuv, frame_id, pub_type, yuv_type):
        eof = int(frame_id * 0.05 * 1e9)
        self.vipc_server.send(yuv_type, yuv, frame_id, eof, eof)
        dat = messaging.new_message(pub_type, valid=True)
        msg = {
            "frameId": frame_id,
            "transform": [1.0, 0.0, 0.0,
                          0.0, 1.0, 0.0,
                          0.0, 0.0, 1.0]
        }
        setattr(dat, pub_type, msg)
        self.pm.send(pub_type, dat)

    def _send_item(self, item):
        pub_type, stream_type, yuv, frame_id = item
        self._send_yuv(yuv, frame_id, pub_type, stream_type)

    def camera_reader(self, cam, q):
        rk = Ratekeeper(20, None)
        try:
            for yuv in cam.read_frames():
                item = (cam.cam_type_state, cam.stream_type, yuv, cam.cur_frame_id)
                q.put(item)
                cam.cur_frame_id += 1
                rk.keep_time()
        except Exception as e:
            print(f"摄像头读取线程结束: {e}")

    def sync_thread(self):
        road_queue = self.frame_queues.get("roadCameraState")
        wide_queue = self.frame_queues.get("wideRoadCameraState")
        driver_queue = self.frame_queues.get("driverCameraState")
        sync_mode = (road_queue is not None and wide_queue is not None)

        # 队列获取超时时间（秒），防止一个摄像头卡死拖垮全部
        GET_TIMEOUT = 1.0

        while True:
            if sync_mode:
                # 非阻塞发送 driver 帧
                if driver_queue:
                    try:
                        driver_item = driver_queue.get_nowait()
                        if driver_item is not None:
                            self._send_item(driver_item)
                    except queue.Empty:
                        pass

                # 带超时地同步等待 road 和 wide
                try:
                    road_item = road_queue.get(timeout=GET_TIMEOUT)
                except queue.Empty:
                    print("警告: road 队列超时，跳过本帧同步")
                    continue
                try:
                    wide_item = wide_queue.get(timeout=GET_TIMEOUT)
                except queue.Empty:
                    print("警告: wide 队列超时，跳过本帧同步")
                    continue

                if road_item is None or wide_item is None:
                    break
                self._send_item(road_item)
                self._send_item(wide_item)
            else:
                # 非同步模式：轮询所有队列
                active = False
                for _, q in self.frame_queues.items():
                    try:
                        item = q.get_nowait()
                        if item is not None:
                            self._send_item(item)
                            active = True
                    except queue.Empty:
                        pass
                if not active:
                    time.sleep(0.002)

    def run(self):
        threads = []
        for cam in self.cameras:
            q = self.frame_queues[cam.cam_type_state]
            t = threading.Thread(target=self.camera_reader, args=(cam, q))
            t.daemon = True
            t.start()
            threads.append(t)

        sync_t = threading.Thread(target=self.sync_thread)
        sync_t.daemon = True
        sync_t.start()
        threads.append(sync_t)

        for t in threads:
            t.join()


def main():
    camerad = Camerad()
    camerad.run()


if __name__ == "__main__":
    main()
