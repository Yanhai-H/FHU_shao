"""功能 8 的棋盘格去畸变预览与雷达建图。"""
import argparse
from pathlib import Path
import sys
import threading
import time

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "07_sentry_lidar_foxglove"))
from foxglove_sentry import Hub, IMAGE_SCHEMA, WsServer
from lidar_bridge import LidarPublisher, POINT_SCHEMA, set_image_schema


class ReadOnlyServer(WsServer):
    def _server_info(self, client):
        client.send_text({
            "op": "serverInfo",
            "name": "Chessboard and LiDAR",
            "capabilities": [],
            "supportedEncodings": ["json"],
        })
        client.send_text({
            "op": "advertise",
            "channels": [channel.wire() for channel in self.hub.channels.values()],
        })


def load_calibration(path):
    storage = cv2.FileStorage(str(path), cv2.FILE_STORAGE_READ)
    try:
        if not storage.isOpened():
            raise ValueError(f"无法读取标定文件 {path}")
        matrix = storage.getNode("cameraMatrix").mat()
        distortion = storage.getNode("dist_coeffs").mat()
        size = storage.getNode("cameraResolution")
        if not size.isSeq() or size.size() != 2:
            raise ValueError(f"缺少有效的 cameraResolution：{path}")
        width, height = int(size.at(0).real()), int(size.at(1).real())
    finally:
        storage.release()

    if (matrix is None or matrix.shape != (3, 3) or not np.isfinite(matrix).all()
            or matrix[0, 0] <= 0 or matrix[1, 1] <= 0
            or distortion is None or distortion.size not in (4, 5, 8, 12, 14)
            or not np.isfinite(distortion).all() or width <= 0 or height <= 0):
        raise ValueError(f"标定结果中的内参、畸变系数或分辨率无效：{path}")

    maps = cv2.initUndistortRectifyMap(
        matrix, distortion.reshape(-1), None, matrix, (width, height), cv2.CV_16SC2
    )
    return (width, height), maps


def publish_camera(hub, stop, source, calibration):
    capture = cv2.VideoCapture(source)
    try:
        if not capture.isOpened():
            print(f"[camera] 无法打开 {source}，雷达建图继续运行", file=sys.stderr, flush=True)
            return

        live = isinstance(source, int)
        if live and calibration:
            width, height = calibration[0]
            capture.set(cv2.CAP_PROP_FRAME_WIDTH, width)
            capture.set(cv2.CAP_PROP_FRAME_HEIGHT, height)

        fps = capture.get(cv2.CAP_PROP_FPS)
        interval = 1 / fps if not live and np.isfinite(fps) and fps > 0 else 0.1
        warned = False
        while not stop.is_set():
            started = time.monotonic()
            ok, frame = capture.read()
            if not ok:
                print("[camera] 视频结束或相机停止出帧", flush=True)
                return

            stamp = time.time_ns()
            images = [("/camera/raw", frame)]
            if calibration and frame.shape[1::-1] == calibration[0]:
                corrected = cv2.remap(frame, *calibration[1], cv2.INTER_LINEAR)
                images.append(("/camera/undistorted", corrected))
            elif calibration and not warned:
                print(f"[camera] 当前分辨率 {frame.shape[1::-1]} 与标定分辨率 "
                      f"{calibration[0]} 不符，仅显示原图", file=sys.stderr, flush=True)
                warned = True

            for topic, image in images:
                ok, jpeg = cv2.imencode(".jpg", image)
                if ok:
                    hub.push_image(topic, jpeg.tobytes(), "camera", ts_ns=stamp)
            stop.wait(max(0, interval - (time.monotonic() - started)))
    except cv2.error as error:
        print(f"[camera] 图像处理失败：{error}", file=sys.stderr, flush=True)
    finally:
        capture.release()


def main():
    parser = argparse.ArgumentParser(description="功能 8：棋盘格去畸变预览与雷达建图")
    camera = parser.add_mutually_exclusive_group()
    camera.add_argument("--camera", type=int, default=0, help="OpenCV 相机编号，默认 0")
    camera.add_argument("--video", type=Path, help="用本地视频替代相机")
    camera.add_argument("--no-camera", action="store_true", help="只显示雷达建图数据")
    parser.add_argument("--calibration", type=Path, help="棋盘格标定生成的 OpenCV XML")
    parser.add_argument("--no-lidar", dest="lidar", action="store_false", help="只显示相机图像")
    parser.add_argument("--lidar-host", default="", help="连接雷达的本机网卡 IP")
    parser.add_argument("--lidar-ip", default="", help="雷达 IP")
    parser.add_argument("--host", default="127.0.0.1", help="Foxglove WebSocket 监听地址")
    parser.add_argument("--ws-port", type=int, default=8765, help="Foxglove WebSocket 监听端口")
    parser.add_argument("--check", action="store_true", help="检查依赖和标定文件")
    args = parser.parse_args()
    args.goal_port = args.nav_port = 0
    args.nav_send = False
    args.clearance = 0.28
    args.z_min, args.z_max = -0.25, 0.65
    args.cloud_fps, args.cloud_max = 6.0, 8000
    args.map_fps, args.map_scale = 2.0, 2

    path = args.calibration or Path("chessboard_camera_parameters.xml")
    calibration = None
    if args.check or not args.no_camera:
        if args.calibration or path.is_file():
            try:
                calibration = load_calibration(path)
            except (cv2.error, OSError, ValueError) as error:
                parser.error(f"标定文件读取失败：{error}")
            print(f"[calibration] {path}，分辨率 {calibration[0][0]}×{calibration[0][1]}", flush=True)
        else:
            print("[calibration] 请先用 start.sh --calibrate 采集内参，当前可查看原图", flush=True)

    if args.check:
        print(f"[check] OpenCV {cv2.__version__}，NumPy {np.__version__}", flush=True)
        return

    hub = Hub()
    set_image_schema(IMAGE_SCHEMA)
    for topic in ("/camera/raw", "/camera/undistorted", "/map/image"):
        hub.ensure(topic, "foxglove.CompressedImage", IMAGE_SCHEMA)
    for topic in ("/lidar/points", "/map/cells"):
        hub.ensure(topic, "foxglove.PointCloud", POINT_SCHEMA)
    hub.ensure("/nav/scene", "foxglove.SceneUpdate")
    hub.ensure("/lidar/online")

    try:
        server = ReadOnlyServer(hub, args.host, args.ws_port)
    except OSError as error:
        parser.exit(1, f"Foxglove WebSocket 启动失败：{error}\n")

    stop = threading.Event()
    lidar = LidarPublisher(hub, args) if args.lidar else None
    camera_worker = None
    try:
        if lidar:
            lidar.start()
        if not args.no_camera:
            source = str(args.video) if args.video is not None else args.camera
            camera_worker = threading.Thread(
                target=publish_camera, args=(hub, stop, source, calibration), daemon=True
            )
            camera_worker.start()
        while True:
            server.poll(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        if lidar:
            lidar.shutdown()
        if camera_worker:
            camera_worker.join(timeout=1.0)
        for client in hub.clients:
            client.close()
        server.lsock.close()


if __name__ == "__main__":
    main()
