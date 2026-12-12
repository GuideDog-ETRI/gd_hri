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
