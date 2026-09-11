# Capstone 실험 대시보드

협업(v4_2)과 비협업(One_AMR) 실험을 브라우저에서 기동·감시하고 KPI 를 본다.

```bash
python3 ~/Capstone-Dashboard/dashboard.py
# → http://127.0.0.1:8770
```

ROS 를 소스하지 않으므로 아무 터미널에서나 띄우면 된다. 파이썬 표준 라이브러리만 쓴다
(pip 설치 없음 — 두 저장소의 관례를 따랐다).

## 쓰는 법

1. **주문**을 체크박스로 고른다. **체크한 순서가 곧 실행 순서**이고, 옆의 ①②③ 배지가 순번이다.
   정규 실험은 `prefix 순서로 채우기` 로 한 번에 넣는다(고정 순서 `E K B H F L C I D G A J` 의 앞 N개).
2. 아래 **다음 실행에 적용될 파레트 주문 순서**에서 결과 폴더 이름과 기존 회차 수를 확인한다.
3. **반복 횟수 / 타임아웃**을 확인하고 위의 실행 버튼 4개 중 하나를 누른다.
   Isaac Sim → Nav2 → 플래너가 순서대로 자동 기동한다. **Play 를 누를 필요가 없다.**
4. 실행이 끝나면 아래 **KPI 창**에서 조건을 고르고 `결과 보기` 를 누른다 —
   간트차트·구간별 시간·회차별 원자료가 담긴 `kpi_report.html` 이 그대로 열린다.

## 실행 버튼 4개

| | GUI | headless |
|---|---|---|
| 비협업 | 창을 띄우고 자동 Play | 창 없음 |
| 협업 | 창을 띄우고 자동 Play | 창 없음 |

### Isaac Sim 종료 버튼

실행 버튼 아래의 `Isaac Sim 종료` 는 **Isaac 만** 끈다(Nav2·플래너는 그대로 둔다 — 그건
`중지 (stop_all.sh)` 담당). 대시보드 밖에서 띄운 잔재도 잡는다. Isaac 이 남아 있으면 다음
실행이 GPU/sim 컨텍스트 충돌로 segfault 나므로 정리 수단이 따로 필요하다.

Isaac 은 기동 경로에 따라 프로세스 이름이 전혀 다르다:

| 기동 | 프로세스 |
|---|---|
| `run_isaac.sh` | `~/isaacsim/kit/kit` (Kit 바이너리) |
| `run_isaac_headless.sh` (GUI·headless 공통) | `~/isaacsim/python.sh` 래퍼 + `~/isaacsim/kit/python/bin/python3` |

**`stop_all.sh` 는 `pkill -f "isaacsim/kit/kit"` 하나만 쓰므로 헤드리스/GUI 러너를 못 죽인다.**
그래서 이 버튼은 네 패턴을 모두 보고, 프로세스 **그룹**이 아니라 PID 를 하나씩(자손 포함)
종료한다 — 터미널에서 직접 띄운 Isaac 은 그 터미널의 잡 그룹에 속할 수 있어 `killpg` 가
남의 셸까지 끌고 갈 수 있기 때문이다. SIGTERM 으로 6초 기다린 뒤 남은 것만 SIGKILL 한다.

네 버튼 모두 `run_isaac_headless.sh` 를 쓰고 `CAPSTONE_HEADLESS` 만 다르다(GUI=0, headless=1).
`run_isaac.sh` 는 쓰지 않는다 — 그건 사람이 스테이지 열기 → Script Editor 브리지 실행 → Play 를
손으로 해야 한다. `run_isaac_headless.py` 가 그 순서를 코드로 수행하므로 창을 띄운 채로도
Play 가 필요 없다.

KPI 는 시뮬레이션 시간으로 기록되므로(`use_sim_time: True`) **GUI 와 headless 의 KPI 숫자는
서로 비교할 수 있다.** 달라지는 것은 벽시계 소요와 타임아웃 여유뿐이다.

## 주의

- **두 버전은 동시에 못 돌린다.** `ROS_DOMAIN_ID` 가 같고, 패키지 이름이 둘 다
  `amr_navigation` 이며, GPU 가 하나다. 대시보드가 실행 슬롯 하나로 강제한다.
- **주문 파일은 플래너 기동 시 1회만 읽힌다.** 그래서 실행 중에는 체크박스가 잠긴다.
  대시보드는 실행 직후 플래너 로그(협업) 또는 `order_status.json`(비협업)에서 **실제 적재된
  주문 큐**를 읽어 대조하고, 어긋나면 빨간 배너를 띄운다.
- **원래 `PalletBin_Order` 는 처음 실행할 때 한 번만** `PalletBin_Order.dashboard_orig` 로
  백업된다(이후 덮어쓰지 않음). 되돌리려면 `POST /api/order/restore`.
- **회차 타임아웃은 벽시계**다(`experiment_runner` 는 `use_sim_time` 을 켜지 않는다).
  기본 2500 초는 RTF 27% 에서 주문 3개까지가 한계라, 주문이 4개 이상이면 정상 진행 중인
  회차가 FAILED 로 기록된다. 대시보드가 주문 수에서 자동 추정해 넘긴다(`자동` 버튼으로 복귀).
- **자유 순서로 고른 실행은 '다중 주문 KPI' 창에 나타나지 않는다.** 그 창은 prefix 규칙
  고정이기 때문이다. 미리보기에 그렇게 안내가 뜬다. 주문 수 효과와 라인 효과를 분리하려면
  순서를 섞지 말 것.
- **async rendering 은 RTX 라이다를 죽인다.** 켜면 scan 토픽에 퍼블리셔만 있고 메시지가
  하나도 안 나와 AMCL 이 `map→odom` 을 못 내고, Nav2 가
  `Invalid frame ID "map"` 으로 무한 대기하다 기동에 실패한다. 대시보드는 항상
  `CAPSTONE_ASYNC_RENDERING=0` 으로 띄운다(2026-09-07 이전에는 `run_isaac_headless.py` 의
  보호가 headless 에만 걸려 있어 **GUI 모드에서 이 사고가 났다** — 두 저장소 모두 수정함).
- **원격 접속은 SSH 포트포워딩으로.** `/api/run/start` 는 사실상 임의 워크로드 실행이고
  인증이 없어서 `127.0.0.1` 에만 바인딩한다.

## 구성

| 파일 | 역할 |
|---|---|
| `dashboard.py` | 엔트리포인트 — 설정 로드, 이전 실행 복구, 서버 기동 |
| `config.json` | 두 프로젝트 경로, 환경변수 차이, prefix 순서, KPI 블록 |
| `runner.py` | 주문 파일 기록/백업, 세 스크립트 spawn/stop/adopt |
| `monitor.py` | 결과 JSON·로그 폴링으로 진행률 산출 |
| `reports.py` | 조건 폴더 열거, KPI HTML 서빙, compare/report CLI 호출 |
| `server.py` | HTTP 라우팅 (표준 라이브러리 `http.server`) |
| `static/` | 단일 페이지 UI (빌드 스텝·CDN 없음) |
| `runs/<run_id>/` | 실행별 `isaac.log` / `nav2.log` / `planner.log` |
| `state/` | `current_run.json`(재시작 복구용), `dashboard.lock` |

대시보드를 껐다 켜도 진행 중이던 실험은 계속 돌고, 다시 붙잡아 감시를 이어간다
(`state/current_run.json` + `/proc/<pid>/cmdline` 대조).

## 저장소 쪽 변경

주문 4개 이상을 돌리려면 `trial_timeout_sec` 을 올릴 수 있어야 해서, 두 저장소에 런치 인자를
추가했다(각 2파일):

- `amr_navigation/launch/amr_navigation.launch.py` — `trial_timeout_sec` 런치 인자 선언 + 러너에 주입
- `run_planner.sh` — `TRIAL_TIMEOUT_SEC` 환경변수를 런치 인자로 전달
- `run_isaac_headless.py` — async rendering 강제 해제를 `if HEADLESS:` 밖으로 꺼냈다.
  GUI 모드에서도 RTX 라이다가 죽기 때문이다(실측).

터미널에서도 쓸 수 있다: `TRIAL_TIMEOUT_SEC=10000 REPEAT_COUNT=10 ./run_planner.sh`
