#!/usr/bin/env bash
# Thor host. First-segment TTS send time for 2 models x 3 engines, same 100 frames, same driver, one after another.
# Everything runs on test ports 56555/56070; nothing is sent to the robot. Writes only under the two bsseo folders.
root=$HOME/gdh/sa_vlm_bsseo; B=$HOME/on-device-guidedog/savlm3_bench_bsseo; BC=/home/gdr/on-device-guidedog/savlm3_bench_bsseo
E=$root/e6_int4_20261213; I=$root/int4_trial_20261213; V=$HOME/gd_project/modules/gd_vln/workspace/src/InternNav/vln-edgellm
O=/home/gdr/on-device-guidedog
if [ ! -f $E/ckpt_e6_q8_dense/hf_quant_config.json ]; then
  echo "== make e6 Q8 hybrid checkpoint"; PYTHONDONTWRITEBYTECODE=1 $V/.venv_quant/bin/python $V/export/make_s2_q8_0_checkpoint.py --src $E/ckpt_e6_from_gguf --out $E/ckpt_e6_q8_dense --keep_dense || echo "Q8 MAKE FAILED"
fi
bench() { docker exec thor_gd_vlm bash -lc "cd $BC && python3 bench.py frames.rgb m_$1.cli.log m_$1.jsonl 56555 56070 > m_$1.bench.log 2>&1"; }
llama() { echo "== $1 $(date +%T)"; : > $B/m_$1.cli.log; docker exec -d thor_gd_vlm bash -lc "$BC/llama_test.sh $2 $3 $BC/m_$1.cli.log"; bench $1; pkill -INT -f "zmq-sub tcp://localhost:56555"; sleep 5; pkill -f "zmq-sub tcp://localhost:56555"; sleep 3; }
edge()  { echo "== $1 $(date +%T)"; : > $B/m_$1.cli.log; SAVLM_CKPT=$2 SAVLM_CACHE=$3 bash $I/run_server_edge.sh --zmq-sub tcp://localhost:56555 --zmq-pub tcp://localhost:56070 > $B/m_$1.cli.log 2>&1 & bench $1; pkill -f "zmq-sub tcp://localhost:56555"; sleep 5; }
for round in 1; do
llama v2_llama  $O/VLM2/savlm-qwen2.5vl-7b-Q4_K_M.gguf $O/VLM2/mmproj-savlm-qwen2.5vl-7b-Q8_0.gguf
edge  v2_q8     $root/hybrid_checkpoint $root/results/hybrid/cache
edge  v2_int4   $I/ckpt_int4_awq $I/speed_int4_awq/cache
llama e6_llama  $O/VLM3/savlm-e6-Q4_K_M.gguf $O/VLM3/mmproj-savlm-e6-Q8_0.gguf
[ -f $E/ckpt_e6_q8_dense/hf_quant_config.json ] && edge e6_q8 $E/ckpt_e6_q8_dense $E/cache_q8
edge  e6_int4   $E/ckpt_e6_int4_awq $E/cache
done
echo "MATRIX_DONE $(date +%T)"
