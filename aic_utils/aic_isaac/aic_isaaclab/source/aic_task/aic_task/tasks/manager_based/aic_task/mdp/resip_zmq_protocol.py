# Copyright (c) 2022-2026, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

from __future__ import annotations

from typing import Any

import msgpack
import numpy as np


def _encode_array(array: np.ndarray) -> dict[str, Any]:
    arr = np.ascontiguousarray(array)
    return {
        "shape": tuple(arr.shape),
        "dtype": str(arr.dtype),
        "data": arr.tobytes(),
    }


def _decode_array(payload: dict[str, Any]) -> np.ndarray:
    data = payload["data"]
    shape = tuple(payload["shape"])
    dtype = np.dtype(payload["dtype"])
    return np.frombuffer(data, dtype=dtype).reshape(shape).copy()


def encode_request(
    request_id: int,
    env_ids: np.ndarray,
    reset_ids: np.ndarray,
    observation_state: np.ndarray,
    image_center: np.ndarray,
    image_left: np.ndarray,
    image_right: np.ndarray,
    chunk_size: int,
) -> bytes:
    payload = {
        "request_id": int(request_id),
        "chunk_size": int(chunk_size),
        "env_ids": _encode_array(env_ids.astype(np.int32)),
        "reset_ids": _encode_array(reset_ids.astype(np.int32)),
        "observation": {
            "state": _encode_array(observation_state.astype(np.float32)),
            "images": {
                "center_camera": _encode_array(image_center.astype(np.float32)),
                "left_camera": _encode_array(image_left.astype(np.float32)),
                "right_camera": _encode_array(image_right.astype(np.float32)),
            },
        },
    }
    return msgpack.packb(payload, use_bin_type=True)


def decode_request(data: bytes) -> dict[str, Any]:
    payload = msgpack.unpackb(data, raw=False)
    return {
        "request_id": int(payload["request_id"]),
        "chunk_size": int(payload["chunk_size"]),
        "env_ids": _decode_array(payload["env_ids"]),
        "reset_ids": _decode_array(payload["reset_ids"]),
        "observation": {
            "state": _decode_array(payload["observation"]["state"]),
            "images": {
                "center_camera": _decode_array(payload["observation"]["images"]["center_camera"]),
                "left_camera": _decode_array(payload["observation"]["images"]["left_camera"]),
                "right_camera": _decode_array(payload["observation"]["images"]["right_camera"]),
            },
        },
    }


def encode_response(
    request_id: int,
    env_ids: np.ndarray,
    action_chunk: np.ndarray,
) -> bytes:
    payload = {
        "request_id": int(request_id),
        "env_ids": _encode_array(env_ids.astype(np.int32)),
        "action_chunk": _encode_array(action_chunk.astype(np.float32)),
    }
    return msgpack.packb(payload, use_bin_type=True)


def decode_response(data: bytes) -> dict[str, Any]:
    payload = msgpack.unpackb(data, raw=False)
    return {
        "request_id": int(payload["request_id"]),
        "env_ids": _decode_array(payload["env_ids"]),
        "action_chunk": _decode_array(payload["action_chunk"]),
    }