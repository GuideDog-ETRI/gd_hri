#!/bin/bash
# INSIDE thor_gd_vlm: operating VLM3 binary on test ports with the given GGUF pair. $1=lm gguf $2=mmproj gguf $3=log
BIN=/home/gdr/on-device-guidedog/VLM3/source/llama.cpp-savlmv3/build/bin
export LD_LIBRARY_PATH="$BIN${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
exec "$BIN/llama-guidedog-cli" -m "$1" --mmproj "$2" \
  -p '[일반] 이미지를 분석하여 목표 위치 (0.5, 0.5)를 기반으로 시각 장애인을 위한 간단한 도보 안내를 제공해 주세요.' \
  -ngl 999 --temp 0.0 --top-k 1 --top-p 1.0 --zmq --zmq-sub tcp://localhost:56555 --zmq-pub tcp://localhost:56070 \
  --dest-desc-rate 1.5 --left-desc-rate 1.5 --right-desc-rate 1.5 --path-desc-rate 1.5 --recommend-rate 1.5 --plain-rate 1.5 > "$3" 2>&1
