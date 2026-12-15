#!/usr/bin/env bash
# Thor host. Trial guidedog VLM server on the Edge-LLM INT4 engine. Extra arguments override the defaults,
# e.g. test ports:  ./run_server_edge.sh --zmq-sub tcp://localhost:56555 --zmq-pub tcp://localhost:56070
# Robot wiring (same as run_vlm3.sh): --zmq-sub tcp://localhost:5555 --zmq-pub tcp://<robot TTS server>:4070 --zmq-ctl tcp://localhost:5556
root=$HOME/gdh/sa_vlm_bsseo; T=$root/int4_trial_20261213
CK=${SAVLM_CKPT:-$T/ckpt_int4_awq}; CACHE=${SAVLM_CACHE:-$T/speed_int4_awq/cache}
cd "$root"; source source_env/bin/activate
export SAVLM_RUNTIME="$PWD/native/lib/_edgellm_runtime.abi3.so" EDGELLM_PLUGIN_PATH="$PWD/native/lib/libNvInfer_edgellm_plugin.so" LD_LIBRARY_PATH="$PWD/native/lib:/usr/local/cuda/targets/sbsa-linux/lib:${LD_LIBRARY_PATH:-}" PYTHONPATH="$root/benchmark/vlm3_speed_20261213/runtime_hook" VLN_EDGELLM_FMHA_V2=1 VLN_EDGELLM_DENSE_MIN_ROWS=2 HF_HUB_OFFLINE=1 PYTHONUNBUFFERED=1
exec python -u "$T/vlm_server_edge.py" --model "$CK" --cache "$CACHE" "$@"
