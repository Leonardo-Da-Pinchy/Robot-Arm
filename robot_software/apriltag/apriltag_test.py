import cv2
import numpy as np
import pyrealsense2 as rs
from pyapriltags import Detector

WIDTH = 640
HEIGHT = 480
FPS = 30
CAMERA_FRAME = "camera_color_optical_frame"  # RGB optical center, not depth/housing center
TAG_SIZE = 0.0238125  # 15/16 inches, meters
AXIS_LENGTH = TAG_SIZE / 2
DISTANCE_OFFSET = 0.0086  # Empirical forward offset, meters
APPLY_OFFSET = False  # Focal length is already included in intrinsics; no physical Z subtraction.


def rotation_to_euler(R):
    # R = Rz(roll) @ Ry(yaw) @ Rx(pitch)
    # Camera axes: X right, Y down, Z forward.
    sy = np.hypot(R[0, 0], R[1, 0])
    if sy >= 1e-6:
        pitch = np.arctan2(R[2, 1], R[2, 2])
        yaw = np.arctan2(-R[2, 0], sy)
        roll = np.arctan2(R[1, 0], R[0, 0])
    else:
        pitch = np.arctan2(-R[1, 2], R[1, 1])
        yaw = np.arctan2(-R[2, 0], sy)
        roll = 0.0
    return np.degrees([roll, pitch, yaw])


# Source-tree fallback retains standalone execution without sourcing ROS.
try:
    from pinchy_perception.camera import rectification_maps
except ModuleNotFoundError as error:
    if error.name not in ('pinchy_perception','pinchy_perception.camera'):raise
    import sys
    from pathlib import Path
    sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/pinchy_perception'))
    from pinchy_perception.camera import rectification_maps


def main():
    detector = Detector(
        families="tag36h11",
        nthreads=4,
        quad_decimate=1.0,
        refine_edges=1
    )

    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_stream(
        rs.stream.color, WIDTH, HEIGHT, rs.format.bgr8, FPS
    )
    started = False
    pause = False

    try:
        profile = pipeline.start(config)
        started = True
        intr = profile.get_stream(
            rs.stream.color
        ).as_video_stream_profile().get_intrinsics()

        camera_matrix = np.array([
            [intr.fx, 0, intr.ppx],
            [0, intr.fy, intr.ppy],
            [0, 0, 1]
        ], dtype=np.float64)
        camera_params = (intr.fx, intr.fy, intr.ppx, intr.ppy)
        distortion = np.array(intr.coeffs, dtype=np.float64)
        zero_distortion = np.zeros(5, dtype=np.float64)

        # Use the SDK's own distortion model to build a rectified image.
        maps = None
        print(f"Distortion model: {intr.model}")
        print(f"Distortion coefficients: {distortion}")
        if intr.model != rs.distortion.none and np.any(distortion):
            print("Building rectification maps...")
            maps = rectification_maps(intr, camera_matrix, distortion)

        print(f"AprilTag pose frame: {CAMERA_FRAME}; tag black-square width {TAG_SIZE} m")
        print(f"Empirical forward correction enabled={APPLY_OFFSET}, offset={DISTANCE_OFFSET} m; revalidate mount/tag calibration")
        print("Camera started. Press q to quit.")
        while True:
            if pause:
                continue
            frames = pipeline.wait_for_frames()
            color_frame = frames.get_color_frame()
            if not color_frame:
                continue

            frame = np.asanyarray(color_frame.get_data())
            if maps is not None:
                frame = cv2.remap(frame, maps[0], maps[1], cv2.INTER_LINEAR)
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            display = frame.copy()

            tags = detector.detect(
                gray, estimate_tag_pose=True,
                camera_params=camera_params, tag_size=TAG_SIZE
            )

            for i in range(len(tags)):
                if i > 8:
                    continue

                tag = tags[i]
                if tag.pose_t is None or tag.pose_R is None:
                    continue
                R = tag.pose_R
                t = tag.pose_t.reshape(3, 1)
                x, y, z = t.flatten()

                # Only correct reported position, not the projection pose.
                if APPLY_OFFSET:
                    z -= DISTANCE_OFFSET
                distance = np.linalg.norm([x, y, z])
                roll, pitch, yaw = rotation_to_euler(R)

                rvec, _ = cv2.Rodrigues(R)
                cv2.drawFrameAxes(
                    display, camera_matrix, zero_distortion,
                    rvec, t, AXIS_LENGTH, 2
                )
                corners = tag.corners.astype(np.int32)
                cv2.polylines(display, [corners], True, (0, 255, 0), 2)
                center = tag.center.astype(int)

                lines = [
                    f"ID: {tag.tag_id}",
                    f"X: {x * 100:.2f} cm",
                    f"Y: {y * 100:.2f} cm",
                    f"Z: {z * 100:.2f} cm",
                    f"Distance: {distance * 100:.2f} cm",
                    f"Roll: {roll:.1f} deg",
                    f"Pitch: {pitch:.1f} deg",
                    f"Yaw: {yaw:.1f} deg"
                ]
                text_x = max(0, min(center[0] + 15, WIDTH - 200))
                text_y = max(20, min(center[1] - 40, HEIGHT - 155))
                for i, line in enumerate(lines):
                    cv2.putText(
                        display, line, (text_x, text_y + i * 18),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1
                    )
                print(" | ".join(lines))

            cv2.imshow("AprilTag Pose Detection", display)
            if (cv2.waitKey(1)) & 0xFF == ord('q'):
                break
            elif (cv2.waitKey(1)) & 0xFF == ord('p'):
                pause = ~pause
            
    except KeyboardInterrupt:
        pass
    finally:
        if started:
            pipeline.stop()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
