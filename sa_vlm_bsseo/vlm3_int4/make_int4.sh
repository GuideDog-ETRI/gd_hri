#!/usr/bin/env bash
# 원본(HF 체크포인트) -> INT4 체크포인트 -> 시험 서버. Thor 호스트에서 실행한다.
#   ./make_int4.sh <원본 체크포인트 폴더> <작업 폴더> [보정 영상 수=32]
# 원본이 없고 llama.cpp GGUF만 있으면 먼저 gguf2hf.py로 체크포인트를 복원해 그 폴더를 넘긴다.
# 읽기만 하는 것: 원본, VLN 양자화 환경(.venv_quant). 쓰는 곳: <작업 폴더>.
set -eu
SRC=$1; T=$2; N=${3:-32}
HERE=$(cd "$(dirname "$0")" && pwd)
V=$HOME/gd_project/modules/gd_vln/workspace/src/InternNav/vln-edgellm
mkdir -p "$T"
export PYTHONDONTWRITEBYTECODE=1 HF_HUB_OFFLINE=1 HF_HOME=$T/hf_home TRITON_PTXAS_PATH=/usr/local/cuda/bin/ptxas
$V/.venv_quant/bin/python -u "$HERE/q_int4.py" "$SRC" "$T/ckpt_int4_awq" int4_awq "$N" 2>&1 | tee "$T/quant.log"
echo "시험 서버: SAVLM_CKPT=$T/ckpt_int4_awq SAVLM_CACHE=$T/cache $HERE/run_server_edge.sh --zmq-sub tcp://localhost:56555 --zmq-pub tcp://localhost:56070"
