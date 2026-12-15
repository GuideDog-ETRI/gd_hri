# Jetson Thor SA-VLM 문장 단위 ZMQ 전송 평가

기존 v2와 TensorRT-Edge-LLM 하이브리드에서 동일한 상세 질문을 사용한다. 각 구성에서 전체 전송과 문장별 전송을 비교한다. 한글 뒤의 마침표·물음표·느낌표에서 전송하고 마지막에 남은 본문을 보낸다. 수신기는 토르 내부 루프백에서 메시지를 바이트 단위로 검증한다.

## 실행 환경

- 토르의 gdr 계정에서 기존 빌드가 있는 `/home/gdr/on-device-guidedog/VLM2`, `thor_gd_vlm:latest` 이미지, Docker NVIDIA 런타임과 호스트의 patch 명령을 사용한다.
- `~/gdh/sa_vlm_bsseo` 아래에 기존 `source_env`, `native/lib`, `hybrid_checkpoint`, `results/hybrid/cache`가 필요하다. 하이브리드 엔진은 TensorRT-Edge-LLM v0.12.0에 InternNav VLN·FMHA-v2·hybrid-q8 패치를 적용한 빌드를 쓴다.
- 두 입력은 같은 순서의 640×448 이미지 100장이다. v2는 `benchmark/1126_baseline/frames.rgb`, 하이브리드는 `results/images/640_000.png`부터 `640_099.png`까지 읽는다. 모델과 입력 데이터는 별도 보관한다.

## 실행

토르에서 이 디렉토리로 이동해 실행한다.

```bash
tmux new-session -d -s savlm_detail 'bash run.sh > /tmp/savlm_detail.log 2>&1'
tail -f /tmp/savlm_detail.log
```

실험마다 새로 만든 `~/gdh/sa_vlm_bsseo/benchmark/sentence_zmq_XXXXXX` 경로를 첫 줄에 출력한다. v2.patch는 해당 경로에만 probe.cpp를 생성한다. 하이브리드는 hybrid.py와 loop.py를 사용한다. 각 조건에서 예열 1건을 제외한 100건을 평가한다. comparison.csv에서 첫 ZMQ 송신 평균·P95와 전체 완료 시간(ms), 평균 토큰 수, 전송 횟수, 같은 모델의 변경 전후 답변 일치 건수를 확인한다.

[실험 보고서](docs/SA_VLM_Thor_Report.pdf) · [1페이지 요약](docs/SA_VLM_Thor_OnePage.pdf) · [메일 초안](docs/SA_VLM_Thor_Email.txt)

## v3 실행 방식 비교 (2026-12-14, 원본 기준)

로봇 Thor의 토르 탑재 현재 모델(v3, llama.cpp Q4) 기준 실험이다. 스크립트는 `vlm3_int4/`에 있다.

v2, v3-e6, v3-e10을 llama.cpp Q4 / Edge-LLM Q8 / Edge-LLM INT4로 비교한 결과는 `docs/SA_VLM_Engine_Compare_Report_20261214.md`(한 장 요약: `docs/SA_VLM_Engine_Compare_OnePage_20261214.pdf`)에 있다. 측정·집계 스크립트는 `vlm3_int4/`의 `run_six.sh`, `run_e10.sh`, `after_six.sh`, `ref_fp16_nl.py`, `six_stat.py`, `make_tables.py`, `q_int4_split.py`다. `bench.py`의 질문은 GDH가 보내는 형태(줄바꿈 포함)로 맞췄다.

| 파일 | 역할 |
|---|---|
| `make_int4.sh`, `q_int4.py` | 원본 체크포인트를 Edge-LLM INT4(AWQ)로 양자화 |
| `gguf2hf.py` | 원본이 없을 때 llama.cpp GGUF에서 체크포인트 복원, v2로 대응 검증 |
| `vlm_server_edge.py`, `run_server_edge.sh` | VLM3 실행 파일과 같은 ZMQ 규약의 Edge-LLM 서버 |
| `bench.py`, `llama_test.sh`, `matrix.sh`, `mstat.py` | 100장 × 3양식 측정과 집계 |
