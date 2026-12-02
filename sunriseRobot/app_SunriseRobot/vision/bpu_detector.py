"""
YOLOv8 detector running on the RDK X3's own neural accelerator (BPU), through Horizon's hobot_dnn.

Models are .bin files converted with Horizon's OpenExplorer toolchain (see vision/bpu_conversion/). Their Detect
head is cut before decoding and returns six NHWC tensors: for each stride (8, 16, 32) the 64-channel DFL box
regression and the per-class logits. Decoding and NMS run here on the CPU, but only for the cells whose target
class logit passes the confidence threshold, which keeps post-processing to a few milliseconds.

Input frames are the raw NV12 buffers of the internal camera (hobot_vio get_img), the same format the BPU takes,
so no colour conversion is needed when the camera resolution matches the model input.
"""
import time
import warnings
from pathlib import Path

import cv2
import numpy as np
from hobot_dnn import pyeasy_dnn as dnn

import args
import global_constants as gc

# class names of the COCO-trained models, in model output order. A model trained on other classes ships its names
# in a text file next to the .bin, one per line, with the same stem and the extension '.names'.
COCO_CLASS_NAMES = [
    'person', 'bicycle', 'car', 'motorcycle', 'airplane', 'bus', 'train', 'truck', 'boat', 'traffic light',
    'fire hydrant', 'stop sign', 'parking meter', 'bench', 'bird', 'cat', 'dog', 'horse', 'sheep', 'cow',
    'elephant', 'bear', 'zebra', 'giraffe', 'backpack', 'umbrella', 'handbag', 'tie', 'suitcase', 'frisbee',
    'skis', 'snowboard', 'sports ball', 'kite', 'baseball bat', 'baseball glove', 'skateboard', 'surfboard',
    'tennis racket', 'bottle', 'wine glass', 'cup', 'fork', 'knife', 'spoon', 'bowl', 'banana', 'apple',
    'sandwich', 'orange', 'broccoli', 'carrot', 'hot dog', 'pizza', 'donut', 'cake', 'chair', 'couch',
    'potted plant', 'bed', 'dining table', 'toilet', 'tv', 'laptop', 'mouse', 'remote', 'keyboard',
    'cell phone', 'microwave', 'oven', 'toaster', 'sink', 'refrigerator', 'book', 'clock', 'vase', 'scissors',
    'teddy bear', 'hair drier', 'toothbrush',
]
# YOLOv8 DFL: each box side is predicted as a distribution over 16 bins
DFL_BINS = 16


class BpuYoloDetector(object):
    def __init__(self, **kwargs):
        parameters = args.import_args(yaml_path=gc.CONFIG_FOLDER_PATH + 'detector.yaml', **kwargs)
        self.verbose = parameters['verbose']
        self.confidence_threshold = parameters['confidence_threshold']
        self.iou_threshold = parameters['iou_threshold']
        # the internal camera is mounted upside down
        self.rotate_180 = parameters['rotate_180']
        # (width, height) of the raw NV12 camera frames
        self.camera_width, self.camera_height = parameters['camera_image_size']
        self.profile = parameters['profile']

        self.model_name = None
        self.model = None
        self.class_names = None
        self.input_width = None
        self.input_height = None
        self.bbox_scales = None
        self.anchors = None
        self.strides = None
        # logit corresponding to confidence_threshold: comparing raw logits avoids a sigmoid over every cell
        self.confidence_logit = -np.log(1 / self.confidence_threshold - 1)
        self.dfl_weights = np.arange(DFL_BINS, dtype=np.float32)

        self.target_class_name = None
        self.target_class_id = -1
        self.no_target_info = {
            'num_targets': 0,
            'highest_confidence': 0,
            'distance_from_center_x': 0,
            'distance_from_center_y': 0,
        }

    def select_model(self, model_name: str) -> None:
        if self.model_name == model_name:
            return
        model_path = Path(gc.GENERIC_MODEL_FOLDER_PATH) / model_name
        if self.verbose >= 1:
            print(f'Loading vision model: {model_name}')
        load_start = time.perf_counter()
        model = dnn.load(str(model_path))[0]

        input_height, input_width = model.inputs[0].properties.shape[2:4]
        outputs = model.outputs
        if len(outputs) != 6:
            raise ValueError(f'{model_name}: expected the 6 outputs of a YOLOv8 BPU detect model, got {len(outputs)}')
        names_path = model_path.with_suffix('.names')
        class_names = names_path.read_text().split('\n') if names_path.exists() else COCO_CLASS_NAMES
        class_names = [name.strip() for name in class_names if name.strip()]
        num_classes = outputs[3].properties.shape[3]
        if num_classes != len(class_names):
            raise ValueError(f'{model_name} has {num_classes} classes, but {len(class_names)} class names are known')

        # box outputs are float32, or int32 when the model was compiled with their dequantize nodes removed
        bbox_scales, anchors, strides = [], [], []
        for output in outputs[:3]:
            if 'int' in str(output.properties.dtype):
                bbox_scales.append(np.asarray(output.properties.scale_data, np.float32)[np.newaxis, :])
            else:
                bbox_scales.append(None)
            grid_height, grid_width = output.properties.shape[1:3]
            ys, xs = np.meshgrid(np.arange(grid_height) + 0.5, np.arange(grid_width) + 0.5, indexing='ij')
            anchors.append(np.stack([xs.ravel(), ys.ravel()], axis=1))
            strides.append(input_height // grid_height)

        self.model = model
        self.model_name = model_name
        self.class_names = class_names
        self.input_width, self.input_height = input_width, input_height
        self.bbox_scales, self.anchors, self.strides = bbox_scales, anchors, strides
        # the class list may have changed: resolve the target again
        self.target_class_name = None
        self.target_class_id = -1
        if (input_width, input_height) != (self.camera_width, self.camera_height):
            warnings.warn(f'{model_name} expects {input_width}x{input_height} frames, the camera gives '
                          f'{self.camera_width}x{self.camera_height}: every frame will be resized on the CPU.')
        if self.profile:
            print(f'[profile] vision model "{model_name}" loaded in {(time.perf_counter() - load_start) * 1000:.0f} ms')

    def select_target(self, target_name: str) -> None:
        if self.target_class_name == target_name:
            return
        if target_name not in self.class_names:
            warnings.warn(f'Target "{target_name}" is not a class of {self.model_name}; '
                          f'keeping previous target "{self.target_class_name}".')
            return
        self.target_class_id = self.class_names.index(target_name)
        self.target_class_name = target_name
        if self.verbose >= 3:
            print(f'target: {target_name}')

    def prepare_frame(self, frame) -> np.ndarray:
        # raw camera NV12 buffer -> contiguous NV12 array at the model input size, upright
        nv12 = np.frombuffer(frame, dtype=np.uint8)
        width, height = self.camera_width, self.camera_height
        y_size = width * height
        y_plane = nv12[:y_size].reshape(height, width)
        uv_plane = nv12[y_size:].reshape(height // 2, width // 2, 2)
        if self.rotate_180:
            y_plane = cv2.flip(y_plane, -1)
            uv_plane = cv2.flip(uv_plane, -1)
        if (width, height) == (self.input_width, self.input_height):
            return np.concatenate([y_plane.ravel(), uv_plane.ravel()])
        # slow path, only when camera and model sizes differ
        bgr = cv2.cvtColor(np.concatenate([y_plane.ravel(), uv_plane.ravel()]).reshape(height * 3 // 2, width),
                           cv2.COLOR_YUV2BGR_NV12)
        bgr = cv2.resize(bgr, (self.input_width, self.input_height))
        i420 = cv2.cvtColor(bgr, cv2.COLOR_BGR2YUV_I420).ravel()
        y_size = self.input_width * self.input_height
        uv_interleaved = i420[y_size:].reshape(2, y_size // 4).T.ravel()
        return np.concatenate([i420[:y_size], uv_interleaved])

    def detect_target(self, nv12: np.ndarray) -> tuple:
        # returns (scores, boxes) of the target class after NMS, boxes as x1, y1, x2, y2 in model input pixels
        outputs = [tensor.buffer for tensor in self.model.forward(nv12)]
        boxes, scores = [], []
        for i in range(3):
            logits = outputs[3 + i].reshape(-1, len(self.class_names))[:, self.target_class_id]
            keep = np.flatnonzero(logits >= self.confidence_logit)
            if keep.size == 0:
                continue
            scores.append(1 / (1 + np.exp(-logits[keep])))
            regression = outputs[i].reshape(-1, 4 * DFL_BINS)[keep].astype(np.float32)
            if self.bbox_scales[i] is not None:
                regression = regression * self.bbox_scales[i]
            regression = regression.reshape(-1, 4, DFL_BINS)
            regression = np.exp(regression - regression.max(axis=2, keepdims=True))
            ltrb = (regression / regression.sum(axis=2, keepdims=True) * self.dfl_weights).sum(axis=2)
            anchors = self.anchors[i][keep]
            boxes.append(np.hstack([anchors - ltrb[:, :2], anchors + ltrb[:, 2:]]) * self.strides[i])
        if not boxes:
            return np.zeros(0, np.float32), np.zeros((0, 4), np.float32)
        boxes, scores = np.concatenate(boxes), np.concatenate(scores)
        xywh = np.hstack([boxes[:, :2], boxes[:, 2:] - boxes[:, :2]])
        kept = np.asarray(cv2.dnn.NMSBoxes(xywh.tolist(), scores.tolist(),
                                           self.confidence_threshold, self.iou_threshold)).reshape(-1)
        return scores[kept], boxes[kept]

    def find_target(self, frame, model_name: str, target_name: str, save: bool = False) -> dict:
        # same output as YoloDetector.find_target:
        #   - number of detections
        #   - confidence of the best detection
        #   - x and y distance of its centre from the image centre, in [-1, 1], with YoloDetector's convention:
        #     x is positive when the target is left of centre, y is positive when it is below centre
        if self.profile:
            t_start = time.perf_counter()
        self.select_model(model_name=model_name)
        self.select_target(target_name=target_name)
        if self.target_class_name is None:
            warnings.warn('Target_class_name is None.')
            return self.no_target_info

        nv12 = self.prepare_frame(frame)
        if self.profile:
            t_prepared = time.perf_counter()
        scores, boxes = self.detect_target(nv12)
        if self.profile:
            t_end = time.perf_counter()
            print(f'[profile] bpu detect total={(t_end - t_start) * 1000:.0f}ms  '
                  f'prepare={(t_prepared - t_start) * 1000:.0f}ms  '
                  f'forward+postprocess={(t_end - t_prepared) * 1000:.0f}ms  detections={len(scores)}')
        if save:
            self._save_frame(nv12, scores, boxes)
        if len(scores) == 0:
            return self.no_target_info

        best = int(scores.argmax())
        x1, y1, x2, y2 = boxes[best]
        normalized_center_x = (x1 + x2) / 2 / self.input_width
        normalized_center_y = (y1 + y2) / 2 / self.input_height
        return {
            'num_targets': len(scores),
            'highest_confidence': float(scores[best]),
            'distance_from_center_x': float(-(normalized_center_x - 0.5) * 2),
            'distance_from_center_y': float((normalized_center_y - 0.5) * 2),
        }

    def _save_frame(self, nv12: np.ndarray, scores: np.ndarray, boxes: np.ndarray) -> None:
        image = cv2.cvtColor(nv12.reshape(self.input_height * 3 // 2, self.input_width), cv2.COLOR_YUV2BGR_NV12)
        for score, (x1, y1, x2, y2) in zip(scores, boxes.astype(int)):
            cv2.rectangle(image, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.putText(image, f'{self.target_class_name} {score:.2f}', (x1, max(y1 - 5, 10)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
        Path(gc.OUTPUT_FOLDER_PATH).mkdir(parents=True, exist_ok=True)
        cv2.imwrite(f'{gc.OUTPUT_FOLDER_PATH}bpu_{time.strftime("%Y%m%d_%H%M%S")}_{time.time() % 1:.3f}.jpg', image)
