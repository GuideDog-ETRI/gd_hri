#!/usr/bin/env bash
set -eu
unset SENTENCE_STREAM
src=$(cd "$(dirname "$0")" && pwd)

root=$HOME/gdh/sa_vlm_bsseo
b=/home/gdr/on-device-guidedog/VLM2
p=$(mktemp -d "$root/benchmark/sentence_zmq_XXXXXX")
echo "Results: $p"
for mode in before after; do
    mkdir "$p/$mode"
    cp "$src/prompt.txt" "$p/$mode/"
done
patch --batch --fuzz=0 -o "$p/probe.cpp" "$b/llama.cpp/tools/mtmd/guidedog-cli.cpp" < "$src/v2.patch"

docker run --rm --network none --runtime nvidia -u "$(id -u):$(id -g)" -v "$b:$b:ro" -v "$p:/trial" -v "$root/benchmark/1126_baseline:/baseline:ro" --entrypoint bash thor_gd_vlm:latest -ec '
 b=/home/gdr/on-device-guidedog/VLM2

 cd "$b/llama.cpp/build/tools/mtmd"
 g++ -std=c++17 $(sed -n "s/^CXX_[A-Z]* = //p" CMakeFiles/llama-guidedog-cli.dir/flags.make) -c /trial/probe.cpp -o /trial/probe.o
 sed "s|CMakeFiles/llama-guidedog-cli.dir/guidedog-cli.cpp.o|/trial/probe.o|;s|../../bin/llama-guidedog-cli|/trial/probe|" CMakeFiles/llama-guidedog-cli.dir/link.txt |bash -e
 export LD_LIBRARY_PATH="$b/llama.cpp/build/bin:${LD_LIBRARY_PATH:-}"
 for GDH_MODE in before after; do
 export GDH_MODE
 if [ "$GDH_MODE" = after ]; then export SENTENCE_STREAM=1; fi
 m=v2
 echo "$GDH_MODE $m started";mkdir -p /trial/$GDH_MODE/$m;cd /trial/$GDH_MODE/$m
 l=savlm-qwen2.5vl-7b-Q4_K_M.gguf
 v=mmproj-savlm-qwen2.5vl-7b-Q8_0.gguf
 /trial/probe -m "$b/$l" --mmproj "$b/$v" -ngl 999 --temp 0 --top-k 1 --top-p 1 --zmq --dest-desc-rate 1.5 --left-desc-rate 1.5 --right-desc-rate 1.5 --path-desc-rate 1.5 --recommend-rate 1.5 -p "unused" </baseline/frames.rgb >responses.log 2>&1
 done'
cd "$root";source source_env/bin/activate
export SAVLM_RUNTIME="$PWD/native/lib/_edgellm_runtime.abi3.so" EDGELLM_PLUGIN_PATH="$PWD/native/lib/libNvInfer_edgellm_plugin.so" LD_LIBRARY_PATH="$PWD/native/lib:/usr/local/cuda/targets/sbsa-linux/lib:${LD_LIBRARY_PATH:-}" PYTHONPATH="$src/runtime_hook" VLN_EDGELLM_FMHA_V2=1 VLN_EDGELLM_DENSE_MIN_ROWS=2 HF_HUB_OFFLINE=1
for mode in before after; do
 if [ "$mode" = after ]; then export SENTENCE_STREAM=1; fi
 echo "$mode hybrid started"
 python -u "$src/hybrid.py" "$p/$mode" >"$p/$mode/hybrid.log" 2>&1 || { tail -15 "$p/$mode/hybrid.log"; exit 1; }
done

cd "$p"
for mode in before after; do
    cp "$mode/v2/metrics.csv" "$mode/v2.csv"
    cp "$mode/v2/answers.bin" "$mode/v2.bin"
done
python "$src/compare.py"
