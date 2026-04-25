# LeRobot Policy Server

This directory contains a ZMQ-based policy server that allows [LeRobot](https://github.com/huggingface/lerobot) models (like ACT or Diffusion) to be used as inference backends within IsaacLab.

## 🚀 Why Use a Separate Server?

IsaacLab and LeRobot have conflicting dependencies (specifically Python versions and package requirements). 
- **IsaacLab** runs on Python 3.11
- **LeRobot** (version 0.5.1+) is optimized for Python 3.12.

By using a ZMQ-based server/client architecture, we can run the policy inference in a dedicated environment while IsaacLab communicates with it via TCP.

---

## 🛠️ Installation

It is **critical** to run the server in a separate virtual environment. We recommend using `uv` for fast dependency management.

```bash
# Create a Python 3.12 environment
uv venv --python 3.12
source .venv/bin/activate

# Install dependencies
uv pip install -r requirements.txt
```

---

## 🏃 Starting the Server

The server requires a LeRobot checkpoint to be available.

### 1. Set Environment Variables
You need to point the server to your model checkpoint.

```bash
# Path to the directory containing 'pretrained_model/'
export LEROBOT_CHECKPOINT=/path/to/your/lerobot/outputs/train/checkpoints/010000/
```

### 2. Run the Server
Launch the server using the `resip_zmq_server.py` script. You must specify the LeRobot backend.

```bash
python resip_zmq_server.py --policy-backend resip_lerobot_backends:AutoBackend --port 5555
```

### Server Arguments
- `--host`: Host to bind the server (default: `127.0.0.1`).
- `--port`: Port to bind the server (default: `5555`).
- `--policy-backend`: The backend class to use. Use `resip_lerobot_backends:AutoBackend` for automatic detection.
- `--action-dim`: Action dimension (only used by the fallback zero-backend).
- `--timeout-ms`: Polling timeout for the socket.

---

## 📦 Checkpoint Structure
The server expects the `LEROBOT_CHECKPOINT` path to contain a `pretrained_model` directory with the following structure:
```text
checkpoint_dir/
└── pretrained_model/
    ├── config.json
    ├── model.safetensors
    ├── policy_preprocessor_step_3_normalizer_processor.safetensors
    └── policy_postprocessor_step_0_unnormalizer_processor.safetensors
```

---

## 🎮 Running the IsaacLab Task

Once the server is running, you can start the IsaacLab task in a **separate terminal** using your standard IsaacLab environment.

```bash
# Source your IsaacLab environment (env_isaaclab.sh or similar) or the venv for isaaclab
source /path/to/isaaclab/env_isaaclab.sh

# Run the AIC task
python source/DexterousManipulation/aic_utils/aic_isaac/aic_isaaclab/scripts/cheat_insertion.py --task AIC-Task-v0 --enable_cameras
```

The script will automatically attempt to connect to the ZMQ server on the default port (`5555`).
