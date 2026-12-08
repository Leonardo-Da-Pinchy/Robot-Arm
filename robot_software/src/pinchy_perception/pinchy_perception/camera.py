"""RealSense RGB acquisition and the existing demo's rectification function."""
import time,json
from pathlib import Path
import cv2
import numpy as np
import pyrealsense2 as rs


def rectification_maps(intr, camera_matrix, distortion):
    size = (intr.width, intr.height)
    if intr.model == rs.distortion.brown_conrady:
        return cv2.initUndistortRectifyMap(
            camera_matrix, distortion, None, camera_matrix,
            size, cv2.CV_32FC1
        )

    if intr.model == rs.distortion.inverse_brown_conrady:
        # Deproject raw pixels onto a unit-depth plane using RealSense.
        # This is a geometric ray calculation, NOT a depth sensor reading.
        u, v = np.meshgrid(
            np.arange(intr.width, dtype=np.float32),
            np.arange(intr.height, dtype=np.float32)
        )
        dx = np.empty_like(u)
        dy = np.empty_like(v)
        for row in range(intr.height):
            for col in range(intr.width):
                x, y, _ = rs.rs2_deproject_pixel_to_point(
                    intr, [float(col), float(row)], 1.0
                )
                dx[row, col] = intr.fx * x + intr.ppx - col
                dy[row, col] = intr.fy * y + intr.ppy - row

        # Invert the raw-to-rectified displacement field to obtain
        # the rectified-to-raw sampling coordinates cv2.remap needs.
        mx, my = u.copy(), v.copy()
        for _ in range(30):
            sx = cv2.remap(dx, mx, my, cv2.INTER_LINEAR,
                           borderMode=cv2.BORDER_REPLICATE)
            sy = cv2.remap(dy, mx, my, cv2.INTER_LINEAR,
                           borderMode=cv2.BORDER_REPLICATE)
            mx, my = u - sx, v - sy
        sx = cv2.remap(dx, mx, my, cv2.INTER_LINEAR,
                       borderMode=cv2.BORDER_REPLICATE)
        sy = cv2.remap(dy, mx, my, cv2.INTER_LINEAR,
                       borderMode=cv2.BORDER_REPLICATE)
        residual = np.hypot(mx + sx - u, my + sy - v)
        valid = ((mx >= 0) & (mx <= intr.width - 1) &
                 (my >= 0) & (my <= intr.height - 1))
        if not np.any(valid) or np.max(residual[valid]) > 0.5:
            raise RuntimeError("Rectification map failed to converge.")
        print(f"Map inversion residual: {np.max(residual[valid]):.3f} px")
        mx[~valid] = -1
        my[~valid] = -1
        return mx, my

    if intr.model == rs.distortion.modified_brown_conrady:
        mx = np.empty((intr.height, intr.width), dtype=np.float32)
        my = np.empty_like(mx)
        for row in range(intr.height):
            for col in range(intr.width):
                ray = [(col - intr.ppx) / intr.fx,
                       (row - intr.ppy) / intr.fy, 1.0]
                mx[row, col], my[row, col] = rs.rs2_project_point_to_pixel(
                    intr, ray
                )
        return mx, my

    raise RuntimeError(f"Unsupported distortion model: {intr.model}")


class RealSenseRGB:
    def __init__(self,serial='',width=640,height=480,fps=30):
        self.pipeline=rs.pipeline();self.started=False
        devices=list(rs.context().query_devices())
        candidates=[d for d in devices if 'D455' in d.get_info(rs.camera_info.name) and
                    (not serial or d.get_info(rs.camera_info.serial_number)==serial)]
        if len(candidates)!=1:raise RuntimeError('Select exactly one connected D455 using camera_serial')
        serial=candidates[0].get_info(rs.camera_info.serial_number)
        # The shared URDF uses unit-specific RGB/depth sensor calibration.
        # Refuse to silently reuse that calibration with another camera.
        for parent in Path(__file__).resolve().parents:
            optics=parent/'calibration/camera_optics.json'
            if optics.exists():
                profile=json.loads(optics.read_text())
                if profile.get('enabled') and profile.get('serial_number')!=serial:
                    raise RuntimeError('Connected D455 serial differs from calibrated camera optics; review camera_optics.json')
                break
        config=rs.config();config.enable_device(serial);config.enable_stream(rs.stream.color,width,height,rs.format.bgr8,fps)
        try:
            profile=self.pipeline.start(config);self.started=True
            color=profile.get_device().first_color_sensor();self.frame_queue_size=None
            if color.supports(rs.option.frames_queue_size):
                color.set_option(rs.option.frames_queue_size,1)
                self.frame_queue_size=int(color.get_option(rs.option.frames_queue_size))
            intr=profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
            self.matrix=np.array([[intr.fx,0.,intr.ppx],[0.,intr.fy,intr.ppy],[0.,0.,1.]])
            self.maps=None
            if intr.model!=rs.distortion.none and np.any(intr.coeffs):
                self.maps=rectification_maps(intr,self.matrix,np.array(intr.coeffs))
            self.serial=serial;self.intrinsics=dict(width=intr.width,height=intr.height,fps=profile.get_stream(rs.stream.color).fps(),fx=intr.fx,fy=intr.fy,cx=intr.ppx,cy=intr.ppy,distortion_model=str(intr.model),coefficients=list(intr.coeffs))
        except Exception:
            self.close();raise
    def read(self):
        frames=self.pipeline.wait_for_frames(timeout_ms=1000)
        for _ in range(8):
            newer=self.pipeline.poll_for_frames()
            if not newer:break
            frames=newer
        frame=frames.get_color_frame()
        if not frame:return None
        received=time.monotonic();image=np.asanyarray(frame.get_data()).copy()
        if self.maps is not None:image=cv2.remap(image,self.maps[0],self.maps[1],cv2.INTER_LINEAR)
        return image,received,dict(sdk_timestamp_ms=frame.get_timestamp(),sdk_timestamp_domain=str(frame.get_frame_timestamp_domain()),stamp_source='host_receipt',frame_queue_size=self.frame_queue_size)
    def close(self):
        if self.started:
            self.started=False
            try:self.pipeline.stop()
            except RuntimeError:pass
