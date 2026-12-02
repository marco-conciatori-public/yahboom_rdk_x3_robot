"""
Vision worker process for continuous tracking: owns the internal camera and runs BpuYoloDetector on the BPU.

It is a separate process because both hobot_vio get_img (waiting up to 1/fps for a frame) and hobot_dnn forward
(~210 ms for yolov8s 640x480) hold the Python GIL while they wait: inside the main app they would freeze every
other thread (controllers, serial receive, audio bridges) for most of the time.

Started by VisionAgent (not a user-facing script): its only argument is the Unix socket path to listen on, where
the app connects. Protocol (multiprocessing.connection, pickled objects):
  app -> worker: first {'video_capture_kwargs': dict, 'detector_kwargs': dict};
                 then {'model_name', 'target_name', 'save'} whenever one changes; None to stop
  worker -> app: {'type': 'ready'} or {'type': 'error', 'message': str};
                 then per processed frame {'type': 'result', 'model_name', 'target_name', 'target_info': dict,
                 'frame_time': time.monotonic() when the frame was taken (system-wide clock), 'brightness': float}
The worker also exits when the app closes the connection (or dies).
"""
import sys
import time
import traceback
from multiprocessing.connection import Listener
from pathlib import Path

import numpy as np

# the app folder, for args / global_constants / vision.*: same result wherever the process is started from
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

AUTHKEY = b'robot_vision_worker'


def grab_fresh_frame(camera) -> tuple:
    # get_img returns queued frames at once and waits ~1/fps for a new one: drain the queue, so detection starts
    # from a frame taken now and not from one queued during the previous inference
    frame = None
    for _ in range(5):
        start = time.monotonic()
        frame = camera.get_img(2)
        if frame is None:
            return None, None
        if time.monotonic() - start > 0.01:
            break
    return frame, time.monotonic()


def serve(conn) -> None:
    from hobot_vio import libsrcampy
    from vision.bpu_detector import BpuYoloDetector

    settings = conn.recv()
    video_capture_kwargs = settings['video_capture_kwargs']
    y_size = video_capture_kwargs['width'] * video_capture_kwargs['height']
    camera = libsrcampy.Camera()
    if camera.open_cam(**video_capture_kwargs) != 0:
        conn.send({'type': 'error', 'message': 'Failed to open camera.'})
        return
    try:
        detector = BpuYoloDetector(**settings['detector_kwargs'])
        conn.send({'type': 'ready'})
        request = None
        while True:
            # apply the latest request; while there is none, wait for it
            while conn.poll(0 if request is not None else 0.1):
                message = conn.recv()
                if message is None:
                    return
                request = message
            if request is None:
                continue
            frame, frame_time = grab_fresh_frame(camera)
            if frame is None:
                time.sleep(0.05)
                continue
            # mean of the NV12 Y plane: cheap brightness, for the automatic headlight
            brightness = float(np.frombuffer(frame, dtype=np.uint8)[:y_size].mean())
            target_info = detector.find_target(frame=frame, model_name=request['model_name'],
                                               target_name=request['target_name'], save=request['save'])
            conn.send({'type': 'result', 'model_name': request['model_name'], 'target_name': request['target_name'],
                       'target_info': target_info, 'frame_time': frame_time, 'brightness': brightness})
    except (EOFError, BrokenPipeError, ConnectionResetError):
        pass  # the app closed the connection
    except Exception as e:
        try:
            conn.send({'type': 'error', 'message': f'{type(e).__name__}: {e}\n{traceback.format_exc()}'})
        except OSError:
            pass
    finally:
        camera.close_cam()


def main(socket_path: str) -> None:
    with Listener(socket_path, family='AF_UNIX', authkey=AUTHKEY) as listener:
        with listener.accept() as conn:
            serve(conn)


if __name__ == '__main__':
    main(socket_path=sys.argv[1])
