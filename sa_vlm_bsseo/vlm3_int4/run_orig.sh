#!/usr/bin/env bash
# Thor host. v3 (savlm e6) ORIGINAL checkpoint -> INT4 (AWQ) -> 100-frame measurement on test ports 56555/56070.
# Calibration: frames 0-42 x 3 formats (128 samples); frames 50-99 are never used for calibration.
# Reads: the original checkpoint, the operating GGUF, VLN's quantization environment. Writes only under this folder and the bench folder.
root=$HOME/gdh/sa_vlm_bsseo; T=$root/v3_int4_orig_20261214; I=$root/int4_trial_20261213; E=$root/e6_int4_20261213
ORIG=$root/v3_original_20261214/savlm_20k_e6_msaitv1krSimCom_kollava_s19000
V=$HOME/gd_project/modules/gd_vln/workspace/src/InternNav/vln-edgellm
B=$HOME/on-device-guidedog/savlm3_bench_bsseo; BC=/home/gdr/on-device-guidedog/savlm3_bench_bsseo
export PYTHONDONTWRITEBYTECODE=1 HF_HUB_OFFLINE=1 HF_HOME=$T/hf_home TRITON_PTXAS_PATH=/usr/local/cuda/bin/ptxas
PY=$V/.venv_quant/bin/python; cd "$T"
echo "== 1 compare operating GGUF with the original $(date +%T)"
PYTHONPATH=$HOME/on-device-guidedog/VLM3/source/llama.cpp-savlmv3/gguf-py $PY -u $E/gguf2hf.py $HOME/on-device-guidedog/VLM3/savlm-e6-Q4_K_M.gguf $ORIG --verify || echo "VERIFY FAILED"
if [ ! -f $T/ckpt_v3_int4_awq/config.json ]; then
  echo "== 2 quantize $(date +%T)"
  $PY -u $T/q_int4_split.py $ORIG $T/ckpt_v3_int4_awq 0 50 || { echo "EXIT 3"; exit 3; }
fi
N=v3orig_int4
echo "== 3 bench $N $(date +%T)"; : > $B/m_$N.cli.log
SAVLM_CKPT=$T/ckpt_v3_int4_awq SAVLM_CACHE=$T/cache bash $I/run_server_edge.sh --zmq-sub tcp://localhost:56555 --zmq-pub tcp://localhost:56070 > $B/m_$N.cli.log 2>&1 &
docker exec thor_gd_vlm bash -lc "cd $BC && python3 bench.py frames.rgb m_$N.cli.log m_$N.jsonl 56555 56070 > m_$N.bench.log 2>&1"
pkill -f "[z]mq-sub tcp://localhost:56555"; sleep 3
echo "ORIG_DONE $(date +%T)"
