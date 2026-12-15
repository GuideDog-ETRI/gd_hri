#!/usr/bin/env bash
# Thor host. Six-configuration comparison with the ORIGINAL checkpoints (v2 and v3 x llama.cpp Q4 / Edge-LLM Q8 / Edge-LLM INT4),
# plus FP16 reference answers of both originals for the quality check. Test ports 56555/56070 only; nothing goes to the robot.
# Writes only under ~/gdh/sa_vlm_bsseo and the bench folder. The operating files are only read.
root=$HOME/gdh/sa_vlm_bsseo; T=$root/six_20261214; R=$root/v3_int4_orig_20261214; I=$root/int4_trial_20261213
V=$HOME/gd_project/modules/gd_vln/workspace/src/InternNav/vln-edgellm; O=/home/gdr/on-device-guidedog
V3=$root/v3_original_20261214/savlm_20k_e6_msaitv1krSimCom_kollava_s19000
V2=$O/VLM2/savlm_v2/savlm_20k_e10_msaitv1kr4formats_s2000
B=$O/savlm3_bench_bsseo; BC=$B
export PYTHONDONTWRITEBYTECODE=1 HF_HUB_OFFLINE=1 HF_HOME=$T/hf_home TRITON_PTXAS_PATH=/usr/local/cuda/bin/ptxas
PY=$V/.venv_quant/bin/python; mkdir -p $T; cd $T
echo "== A wait for the v3 reference $(date +%T)"
until grep -aq REF_DONE $R/ref_fp16.log; do sleep 30; done
tmux kill-session -t v3ref_bsseo 2>/dev/null; sleep 5
echo "== B1 v2 reference (background) $(date +%T)"
$PY -u $R/ref_fp16.py $V2 $B/frames.rgb $T/ref_fp16_v2.jsonl > $T/ref_fp16_v2.log 2>&1 &
REFPID=$!
if [ ! -f $T/ckpt_v3_q8_dense/hf_quant_config.json ]; then
  echo "== B2 v3 Q8 checkpoint $(date +%T)"
  $PY $V/export/make_s2_q8_0_checkpoint.py --src $V3 --out $T/ckpt_v3_q8_dense --keep_dense || echo "Q8 MAKE FAILED"
  [ -f $T/ckpt_v3_q8_dense/config.json ] && mv $T/ckpt_v3_q8_dense/config.json $T/ckpt_v3_q8_dense/config.json.from_original && cp $root/hybrid_checkpoint/config.json $T/ckpt_v3_q8_dense/config.json
fi
if [ ! -f $T/ckpt_v2_int4_awq/config.json ]; then
  echo "== B3 v2 INT4 $(date +%T)"
  $PY -u $R/q_int4_split.py $V2 $T/ckpt_v2_int4_awq 0 50 > $T/quant_v2.log 2>&1 || echo "V2 QUANT FAILED"
fi
echo "== B4 wait for the v2 reference $(date +%T)"; wait $REFPID
bench() { docker exec thor_gd_vlm bash -lc "cd $BC && python3 bench.py frames.rgb s_$1.cli.log s_$1.jsonl 56555 56070 > s_$1.bench.log 2>&1"; }
llama() { echo "== C $1 $(date +%T)"; : > $B/s_$1.cli.log; docker exec -d thor_gd_vlm bash -lc "$BC/llama_test.sh $2 $3 $BC/s_$1.cli.log"; bench $1; pkill -INT -f "[z]mq-sub tcp://localhost:56555"; sleep 5; pkill -f "[z]mq-sub tcp://localhost:56555"; sleep 3; }
edge()  { echo "== C $1 $(date +%T)"; : > $B/s_$1.cli.log; SAVLM_CKPT=$2 SAVLM_CACHE=$3 bash $I/run_server_edge.sh --zmq-sub tcp://localhost:56555 --zmq-pub tcp://localhost:56070 > $B/s_$1.cli.log 2>&1 & bench $1; pkill -f "[z]mq-sub tcp://localhost:56555"; sleep 5; }
llama v2_llama $O/VLM2/savlm-qwen2.5vl-7b-Q4_K_M.gguf $O/VLM2/mmproj-savlm-qwen2.5vl-7b-Q8_0.gguf
edge  v2_q8    $root/hybrid_checkpoint $root/results/hybrid/cache
edge  v2_int4  $T/ckpt_v2_int4_awq $T/cache_v2_int4
llama v3_llama $O/VLM3/savlm-e6-Q4_K_M.gguf $O/VLM3/mmproj-savlm-e6-Q8_0.gguf
edge  v3_q8    $T/ckpt_v3_q8_dense $T/cache_v3_q8
edge  v3_int4  $R/ckpt_v3_int4_awq $R/cache
echo "SIX_DONE $(date +%T)"
