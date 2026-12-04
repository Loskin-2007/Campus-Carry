"""ArUco 单帧检测和摄像头预览。"""

import cv2


def create_detector():
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    return cv2.aruco.ArucoDetector(dictionary, cv2.aruco.DetectorParameters())


def detect_boxes(detector, frame, *, preview=False):
    corners, ids, _ = detector.detectMarkers(frame)
    if ids is None:
        return []
    if preview:
        cv2.aruco.drawDetectedMarkers(frame, corners, ids)
    markers = []
    for marker_id, points in zip(ids.flatten(), corners):
        x, y = points[0].mean(axis=0)
        markers.append((int(marker_id), float(x), float(y), cv2.boundingRect(points[0])))
    return markers


def detect_frame(detector, frame, *, preview=False):
    return [(i, x, y) for i, x, y, _ in detect_boxes(detector, frame, preview=preview)]


def print_markers(markers, prefix=""):
    for marker_id, x, y in markers:
        print(f"{prefix}ID {marker_id} | 中心 ({x:.1f}, {y:.1f}) 像素")


def run_camera(index=0):
    detector = create_detector()
    capture = cv2.VideoCapture(index)
    try:
        if not capture.isOpened():
            print(f"摄像头 {index} 打开失败")
            return 1
        capture.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        capture.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
        print("请将 ArUco 标签放在镜头前，按 Q 退出。")
        frame_count = 0
        while True:
            ok, frame = capture.read()
            if not ok:
                print("无法读取摄像头画面")
                return 1
            frame_count += 1
            markers = detect_frame(detector, frame, preview=True)
            if frame_count % 15 == 0:
                print_markers(markers, f"第 {frame_count} 帧 | ")
            cv2.imshow("Campus Carry - ArUco Detection", frame)
            if cv2.waitKey(1) & 0xFF in (ord("q"), ord("Q")):
                return 0
    finally:
        capture.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    raise SystemExit(run_camera())
