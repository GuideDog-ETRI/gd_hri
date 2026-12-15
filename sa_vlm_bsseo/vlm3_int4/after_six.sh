#!/usr/bin/env bash
# Thor host. After the six-configuration run: FP16 reference answers of both originals with the questions exactly as GDH sends them
# (leading newline before [일반]/[상세]/[요약]). Reads the originals only; writes under six_20261214.
root=$HOME/gdh/sa_vlm_bsseo; T=$root/six_20261214; R=$root/v3_int4_orig_20261214
V=$HOME/gd_project/modules/gd_vln/workspace/src/InternNav/vln-edgellm; O=/home/gdr/on-device-guidedog
export PYTHONDONTWRITEBYTECODE=1 HF_HUB_OFFLINE=1 HF_HOME=$T/hf_home REF_NL=1
until grep -aqE "SIX_DONE" $T/run_six.log; do sleep 30; done
cd $T
$V/.venv_quant/bin/python -u $T/ref_fp16_nl.py $root/v3_original_20261214/savlm_20k_e6_msaitv1krSimCom_kollava_s19000 $O/savlm3_bench_bsseo/frames.rgb $T/refnl_v3.jsonl > $T/refnl_v3.log 2>&1
$V/.venv_quant/bin/python -u $T/ref_fp16_nl.py $O/VLM2/savlm_v2/savlm_20k_e10_msaitv1kr4formats_s2000 $O/savlm3_bench_bsseo/frames.rgb $T/refnl_v2.jsonl > $T/refnl_v2.log 2>&1
echo "AFTER_DONE $(date +%T)" >> $T/run_six.log
