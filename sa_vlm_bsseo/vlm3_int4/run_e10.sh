#!/usr/bin/env bash
# Thor host. Adds the e10 checkpoint to the comparison: llama.cpp Q4 / Edge-LLM Q8 / Edge-LLM INT4 + FP16 reference answers.
# Quantization runs alongside the reference runs (no timing there); the timed runs start only when nothing else of ours is running.
root=$HOME/gdh/sa_vlm_bsseo; T=$root/six_20261214; R=$root/v3_int4_orig_20261214; I=$root/int4_trial_20261213
V=$HOME/gd_project/modules/gd_vln/workspace/src/InternNav/vln-edgellm; O=/home/gdr/on-device-guidedog
E10=$root/v3_original_20261214/savlm_20k_e10_msaitv1kr4formatsSimCom_gpu23_s20000
B=$O/savlm3_bench_bsseo; BC=$B
export PYTHONDONTWRITEBYTECODE=1 HF_HUB_OFFLINE=1 HF_HOME=$T/hf_home TRITON_PTXAS_PATH=/usr/local/cuda/bin/ptxas REF_NL=1
PY=$V/.venv_quant/bin/python; cd $T
until grep -aq SIX_DONE $T/run_six.log; do sleep 30; done
echo "== E1 e10 Q8 + INT4 $(date +%T)"
$PY $V/export/make_s2_q8_0_checkpoint.py --src $E10 --out $T/ckpt_e10_q8_dense --keep_dense || echo "E10 Q8 MAKE FAILED"
[ -f $T/ckpt_e10_q8_dense/config.json ] && mv $T/ckpt_e10_q8_dense/config.json $T/ckpt_e10_q8_dense/config.json.from_original && cp $root/hybrid_checkpoint/config.json $T/ckpt_e10_q8_dense/config.json
$PY -u $R/q_int4_split.py $E10 $T/ckpt_e10_int4_awq 0 50 > $T/quant_e10.log 2>&1 || echo "E10 QUANT FAILED"
until grep -aq AFTER_DONE $T/run_six.log; do sleep 30; done
bench() { docker exec thor_gd_vlm bash -lc "cd $BC && python3 bench.py frames.rgb s_$1.cli.log s_$1.jsonl 56555 56070 > s_$1.bench.log 2>&1"; }
llama() { echo "== E2 $1 $(date +%T)"; : > $B/s_$1.cli.log; docker exec -d thor_gd_vlm bash -lc "$BC/llama_test.sh $2 $3 $BC/s_$1.cli.log"; bench $1; pkill -INT -f "[z]mq-sub tcp://localhost:56555"; sleep 5; pkill -f "[z]mq-sub tcp://localhost:56555"; sleep 3; }
edge()  { echo "== E2 $1 $(date +%T)"; : > $B/s_$1.cli.log; SAVLM_CKPT=$2 SAVLM_CACHE=$3 bash $I/run_server_edge.sh --zmq-sub tcp://localhost:56555 --zmq-pub tcp://localhost:56070 > $B/s_$1.cli.log 2>&1 & bench $1; pkill -f "[z]mq-sub tcp://localhost:56555"; sleep 5; }
llama e10_llama $O/VLM3/savlm-e10-Q4_K_M.gguf $O/VLM3/mmproj-savlm-e10-Q8_0.gguf
edge  e10_q8    $T/ckpt_e10_q8_dense $T/cache_e10_q8
edge  e10_int4  $T/ckpt_e10_int4_awq $T/cache_e10_int4
echo "== E3 e10 reference $(date +%T)"
$PY -u $T/ref_fp16_nl.py $E10 $B/frames.rgb $T/refnl_e10.jsonl > $T/refnl_e10.log 2>&1
echo "E10_DONE $(date +%T)"
