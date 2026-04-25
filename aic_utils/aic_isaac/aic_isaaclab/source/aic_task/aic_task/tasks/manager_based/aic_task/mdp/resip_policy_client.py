# Copyright (c) 2022-2026, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

from __future__ import annotations

import numpy as np
import torch
import zmq

from .resip_zmq_protocol import decode_response, encode_request


class ResiPPolicyClient:
    """Thin ZMQ REQ client used by the IsaacLab process (Python 3.11)."""

    def __init__(
        self,
        host: str,
        port: int,
        timeout_ms: int,
        chunk_size: int,
        device: str,
    ):
        self._device = device
        self._chunk_size = chunk_size
        self._request_id = 0

        self._ctx = zmq.Context()
        self._socket = self._ctx.socket(zmq.REQ)
        self._socket.connect(f"tcp://{host}:{port}")
        self._socket.setsockopt(zmq.RCVTIMEO, timeout_ms)
        self._socket.setsockopt(zmq.SNDTIMEO, timeout_ms)

        self._pending_reset_ids = np.array([], dtype=np.int32)

    def close(self):
        self._socket.close(0)
        self._ctx.term()

    def queue_reset_ids(self, reset_ids: torch.Tensor | None):
        if reset_ids is None or reset_ids.numel() == 0:
            return
        ids = reset_ids.detach().to("cpu", dtype=torch.int32).numpy()
        self._pending_reset_ids = np.unique(np.concatenate([self._pending_reset_ids, ids]))

    def fetch_action_chunk(
        self,
        env_ids: torch.Tensor,
        obs_dict: dict[str, torch.Tensor],
    ) -> tuple[torch.Tensor, torch.Tensor]:
        env_ids_np = env_ids.detach().to("cpu", dtype=torch.int32).numpy()

        request = encode_request(
            request_id=self._request_id,
            env_ids=env_ids_np,
            reset_ids=self._pending_reset_ids,
            observation_state=obs_dict["observation.state"].detach().to("cpu").numpy(),
            image_center=obs_dict["observation.images.center_camera"].detach().to("cpu").numpy(),
            image_left=obs_dict["observation.images.left_camera"].detach().to("cpu").numpy(),
            image_right=obs_dict["observation.images.right_camera"].detach().to("cpu").numpy(),
            chunk_size=self._chunk_size,
        )

        self._socket.send(request)
        self._pending_reset_ids = np.array([], dtype=np.int32)
        response = decode_response(self._socket.recv())

        if response["request_id"] != self._request_id:
            raise RuntimeError(
                f"ResiP policy server request mismatch: expected {self._request_id}, got {response['request_id']}"
            )
        self._request_id += 1

        resp_env_ids = torch.from_numpy(response["env_ids"]).to(device=self._device, dtype=torch.long)
        resp_chunk = torch.from_numpy(response["action_chunk"]).to(device=self._device, dtype=torch.float32)
        return resp_env_ids, resp_chunk