from __future__ import annotations

import argparse
import importlib
import importlib.util
import inspect
import logging
import os
import signal
from pathlib import Path
from dataclasses import dataclass, field
from typing import Any, Callable, MutableMapping, Sequence

import numpy as np
import zmq

"""ResiP ZMQ REP server implementation.

This server listens for policy requests from the ResiP ZMQ client, processes them using a user-provided backend, and responds with action chunks. 

Usage:
1. Export the environment variables: 
    - RESIP_POLICY_SERVER_HOST: Host to bind the server (default: 127.0.0.1)
    - RESIP_POLICY_SERVER_PORT: Port to bind the server (default: 5555)
    - RESIP_POLICY_SERVER_TIMEOUT_MS: Polling timeout in milliseconds (default: 5000)
    - RESIP_POLICY_IMAGE_SCALE: Optional image scaling factor for the backend (default: 1.0)
    - RESIP_POLICY_BACKEND: Optional backend specification in the form "module:attribute". If not provided, a default zero-action backend is used.
    - LEROBOT_CHECKPOINT: Absolute path to the LERobot checkpoint for the example backend.
    - RESIP_SERVER_LOG_DIR: Directory for server logs.
    - RESIP_SERVER_CACHE_DIR: Directory for server cache.
    
    ```bash
    export LEROBOT_CHECKPOINT=/absolute/path/to/lerobot/checkpoints/last.ckpt
    export RESIP_SERVER_LOG_DIR=/home/faps-ubuntu24/IsaacLab/logs/resip_server
    export RESIP_SERVER_CACHE_DIR=/home/faps-ubuntu24/IsaacLab/outputs/resip_server_cache
    ```
2. Run the server: (few of the env variables can also be set via command-line arguments)
    ```bash
    python resip_zmq_policy_server.py --host 127.0.0.1 --port 5555 --timeout-ms 5000 --action-dim 6
    ```

"""


def _load_protocol_module() -> Any:
    protocol_path = Path(
        os.getenv(
            "RESIP_PROTOCOL_PATH",
            "/home/faps-ubuntu24/IsaacLab/source/DexterousManipulation/aic_utils/aic_isaac/aic_isaaclab/source/aic_task/aic_task/tasks/manager_based/aic_task/mdp/resip_zmq_protocol.py",
        )
    )
    spec = importlib.util.spec_from_file_location("resip_zmq_protocol", protocol_path)
    if spec is None or spec.loader is None:
        raise ImportError(f"Unable to load protocol module from {protocol_path}")

    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


_protocol = _load_protocol_module()
decode_request = _protocol.decode_request
encode_response = _protocol.encode_response

LOGGER = logging.getLogger("resip_zmq_server")


@dataclass
class EnvChunkState:
    last_action_chunk: np.ndarray | None = None
    generation: int = 0
    metadata: dict[str, Any] = field(default_factory=dict)


BackendFn = Callable[[dict[str, Any], MutableMapping[int, EnvChunkState]], np.ndarray]


class ZeroPolicyBackend:
    def __init__(self, action_dim: int = 6) -> None:
        self.action_dim = int(action_dim)

    def __call__(self, request: dict[str, Any], server_state: MutableMapping[int, EnvChunkState]) -> np.ndarray:
        env_ids = np.asarray(request["env_ids"], dtype=np.int32)
        chunk_size = int(request["chunk_size"])
        return np.zeros((env_ids.shape[0], chunk_size, self.action_dim), dtype=np.float32)


def _coerce_backend(candidate: Any) -> BackendFn:
    if hasattr(candidate, "infer") and callable(candidate.infer):
        return candidate.infer

    if callable(candidate):
        return candidate

    raise TypeError("policy backend must be callable or expose an infer method")


def load_backend(spec: str | None, action_dim: int) -> BackendFn:
    if not spec:
        LOGGER.info("No policy backend specified; using ZeroPolicyBackend(action_dim=%d)", action_dim)
        return ZeroPolicyBackend(action_dim=action_dim)

    module_name, attribute_name = spec.split(":", 1)
    module = importlib.import_module(module_name)
    candidate = getattr(module, attribute_name)

    if inspect.isclass(candidate):
        candidate = candidate()

    return _coerce_backend(candidate)


class ResiPZmqServer:
    def __init__(
        self,
        host: str,
        port: int,
        backend: BackendFn,
        *,
        timeout_ms: int = 5000,
        zmq_context: zmq.Context | None = None,
    ) -> None:
        self.host = host
        self.port = int(port)
        self.backend = backend
        self.timeout_ms = int(timeout_ms)
        self._context = zmq_context or zmq.Context.instance()
        self._socket = self._context.socket(zmq.REP)
        self._socket.bind(f"tcp://{self.host}:{self.port}")
        self._poller = zmq.Poller()
        self._poller.register(self._socket, zmq.POLLIN)
        self._server_state: MutableMapping[int, EnvChunkState] = {}
        self._running = True

    def close(self) -> None:
        if self._socket is not None:
            self._poller.unregister(self._socket)
            self._socket.close(linger=0)
            self._socket = None

    def stop(self) -> None:
        self._running = False

    def _reset_envs(self, reset_ids: np.ndarray) -> None:
        for env_id in np.asarray(reset_ids, dtype=np.int32).tolist():
            self._server_state.pop(int(env_id), None)

    def _store_action_chunk(self, env_ids: np.ndarray, action_chunk: np.ndarray) -> None:
        for index, env_id in enumerate(np.asarray(env_ids, dtype=np.int32).tolist()):
            previous_state = self._server_state.get(int(env_id), EnvChunkState())
            self._server_state[int(env_id)] = EnvChunkState(
                last_action_chunk=np.asarray(action_chunk[index], dtype=np.float32).copy(),
                generation=previous_state.generation + 1,
            )

    def _normalize_action_chunk(self, env_ids: np.ndarray, chunk_size: int, action_chunk: np.ndarray) -> np.ndarray:
        normalized = np.asarray(action_chunk, dtype=np.float32)
        env_count = int(np.asarray(env_ids, dtype=np.int32).shape[0])

        if normalized.ndim == 2:
            if normalized.shape[0] != env_count:
                raise ValueError(
                    f"action_chunk first dimension must match env count: {normalized.shape[0]} != {env_count}"
                )
            return normalized

        if normalized.ndim != 3:
            raise ValueError("action_chunk must have shape (K, A) or (K, T, A)")

        if normalized.shape[0] != env_count:
            raise ValueError(
                f"action_chunk first dimension must match env count: {normalized.shape[0]} != {env_count}"
            )

        if normalized.shape[1] == 1 and chunk_size > 1:
            normalized = np.repeat(normalized, chunk_size, axis=1)

        return normalized

    def _serve_request(self, payload: bytes) -> bytes:
        request = decode_request(payload)

        request_id = int(request["request_id"])
        env_ids = np.asarray(request["env_ids"], dtype=np.int32)
        reset_ids = np.asarray(request["reset_ids"], dtype=np.int32)
        chunk_size = int(request["chunk_size"])

        self._reset_envs(reset_ids)

        action_chunk = self.backend(request, self._server_state)
        action_chunk = self._normalize_action_chunk(env_ids, chunk_size, action_chunk)
        self._store_action_chunk(env_ids, action_chunk)

        response_env_ids = np.asarray(env_ids, dtype=np.int32)
        return encode_response(request_id=request_id, env_ids=response_env_ids, action_chunk=action_chunk)

    def serve_forever(self) -> None:
        LOGGER.info(
            "ResiP ZMQ server listening on tcp://%s:%d (timeout_ms=%d)",
            self.host,
            self.port,
            self.timeout_ms,
        )
        while self._running:
            events = dict(self._poller.poll(self.timeout_ms))
            if self._socket not in events:
                continue

            payload = self._socket.recv()
            response = self._serve_request(payload)
            self._socket.send(response)


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="ResiP ZMQ REP server")
    parser.add_argument("--host", default=os.getenv("RESIP_POLICY_SERVER_HOST", "127.0.0.1"))
    parser.add_argument(
        "--port",
        type=int,
        default=int(os.getenv("RESIP_POLICY_SERVER_PORT", "5555")),
    )
    parser.add_argument(
        "--timeout-ms",
        type=int,
        default=int(os.getenv("RESIP_POLICY_SERVER_TIMEOUT_MS", "5000")),
        help="Reserved for parity with the IsaacLab client; the REP loop remains blocking.",
    )
    parser.add_argument(
        "--policy-backend",
        default=os.getenv("RESIP_POLICY_BACKEND"),
        help="Optional module:attribute backend factory or callable. Defaults to a zero-action backend.",
    )
    parser.add_argument(
        "--action-dim",
        type=int,
        default=6,
        help="Action dimension used by the default zero backend.",
    )
    parser.add_argument(
        "--log-level",
        default=os.getenv("RESIP_SERVER_LOG_LEVEL", "INFO"),
        choices=("DEBUG", "INFO", "WARNING", "ERROR"),
        help="Logging level for server runtime diagnostics.",
    )
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    logging.basicConfig(
        level=getattr(logging, args.log_level),
        format="%(asctime)s | %(levelname)s | %(name)s | %(message)s",
    )
    backend = load_backend(args.policy_backend, action_dim=args.action_dim)

    backend_name = getattr(backend, "__qualname__", backend.__class__.__name__)
    LOGGER.info("Loaded policy backend: %s", backend_name)

    server = ResiPZmqServer(host=args.host, port=args.port, backend=backend, timeout_ms=args.timeout_ms)

    def _shutdown(_signum: int, _frame: Any) -> None:
        server.stop()

    signal.signal(signal.SIGINT, _shutdown)
    signal.signal(signal.SIGTERM, _shutdown)

    try:
        server.serve_forever()
    finally:
        server.close()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())