# 종방향 감속 후보 관측

`replay_shadow`는 Linux에서 로컬 full rlog의 `modelV2`, `carState`, `carControl`, `controlsState`, `carParams`를 시간순으로 읽는 오프라인 명령이다. 별도 명령을 실행할 때만 JSONL을 출력한다. 차량 프로세스와 연결되는 메시지 발행이나 제어 쓰기 경로가 없다.

```bash
python -m openpilot.kovapilot.longitudinal.replay_shadow /path/to/rlog.zst > /path/to/shadow.jsonl
```

모델 프레임마다 `model_mono_time_ns`, `reason`, `cruise_speed_mps`, `candidate`, `selected`를 기록한다. `selected`는 후보가 운전자 설정속도보다 낮았다는 뜻이다. 후보에는 `source`, `speed_mps`, `observed_at_ns`가 있다. `model_mono_time_ns`는 원본 `longitudinalPlan.modelMonoTime`과 비교할 때 사용할 수 있다. JSONL에는 route 식별자와 위치를 기록하지 않는다.

첫 후보 `model_curve`는 향후 6초간 모델의 종방향 속도와 yaw rate에서 곡률을 추정하고, 횡가속도 관측 기준 2.8 m/s²에 해당하는 속도를 계산한다. 이는 오프라인 비교용 기준값이다. 직접 종방향 지원, 유효한 모델과 차량 상태, 활성 종방향 제어, 초기화된 설정속도를 요구한다. 페달·CANCEL 개입, 순정 ACC, 강제 감속, 유실 또는 250 ms보다 오래된 상태에서는 후보 선정을 건너뛴다. 세그먼트 중간에 `carParams`가 처음 나오면 그 전 프레임은 `longitudinal_unavailable`로 기록한다. 이전 로그의 설정속도는 기존 process replay의 `migrate_carState`로 읽는다.

EV6 기준선을 재현하려면 `opendbc_repo/opendbc/car/tests/routes.py`의 세 번째 `HYUNDAI.KIA_EV6` 공개 route에서 full rlog 0번과 2번을 사용한다. 원본 `carParams.openpilotLongitudinalControl`, `carControl.longActive`를 확인한 뒤 `replay_process_with_name`으로 `plannerd`와 `controlsd`를 각각 재생할 수 있다. shadow 유무를 비교할 때 `logMonoTime`, `longitudinalPlan.processingDelay`, `longitudinalPlan.solverExecutionTime`은 실행 타이밍 필드로 제외한다.

## 내비 카메라 프로필 리플레이

`--navigation`은 순정과 여러 외부 제공자에서 정규화한 카메라 JSONL을 읽는다. `--kova-params`는 재현할 설정의 `KovaParams` 상태를 읽는다. 둘 다 로컬 파일이며 기존 `plannerd`·`controlsd` 출력은 그대로 사용한다.

```bash
python -m openpilot.kovapilot.longitudinal.replay_shadow /path/to/rlog.zst \
  --navigation /path/to/cameras.jsonl --kova-params /path/to/kova_params_state.json > /path/to/shadow.jsonl
```

설정 상태 예시

```json
{"schemaVersion": 1, "revision": 0, "values": {"navigation.speed_camera_profile": 2}}
```

`0` 사용 안 함이 기본값이다. `1` 여유는 첫 수신부터 감속하며 필요 거리 여유가 있으면 접근의 첫 1/4 지점에 목표속도 도달을 계획한다. `2` 균형은 최초 남은 거리의 절반, `3` 근접은 직전 여유 거리에서 목표속도에 도달한다. 직전 여유는 최소 20m와 목표속도로 2초 주행하는 거리 중 큰 값으로 계산한다. 공통 감속도·jerk 한계 내에서 목표를 맞추기 어려우면 실제 계산된 도달 예상 지점을 별도로 기록한다. 통과는 별도의 `passed` 입력으로 확인하며 그 이후에만 프로필별 속도로 상한을 해제한다. 여유의 1/4 지점 및 감속·복귀 수치는 초기 오프라인 검증값이다. plannerd의 앱 과속 카메라(실측 거리)는 2026-12-16(geniu, 12/16 주행: 여유가 첫 수신 800 m 쯤에서 600 m 까지 0.5 m/s²로 짧게 확 줄임)부터 프로필과 상관없이 카메라 600 m 앞(`CAMERA_APPROACH_START_M`, 더 가까이에서 처음 받으면 바로, 0.5 m/s²로 모자라면 그만큼 일찍)에서 시작해 100 m 앞(`CAMERA_MIN_FINISH_M`)까지 고르게 줄인다(80→60 km/h: 최대 약 0.27 m/s²). 프로필은 통과 뒤 복귀만 바꾼다. 순정 내비 추정 거리·구간 안·도로 제한·방지턱은 그대로.

카메라 입력의 한 줄 예시

```json
{"source":"vehicle","session":"a","event_id":"camera_1","sequence":1,"observed_ns":100000000000,"received_ns":100000000000,"state":"present","road_match":true,"distance_m":400,"target_mps":16.67}
```

- `source`는 `vehicle`, `external_a`처럼 개인 정보가 없는 제공자 별칭을 사용한다. 같은 카메라는 소스가 달라도 같은 정규화 `event_id`를 쓰고, 이후 별개 접근에는 새 이벤트 ID를 쓴다. 도로 일치 여부와 중복 매칭은 입력을 정규화하는 단계에서 판단한다.
- 두 시각은 rlog와 같은 단조 시계 기준이다. `observed_ns`는 재전송이 업데이트하지 않는 최초 원본 관측 시각, `received_ns`는 리플레이에서 행을 전달할 시각이다. 마지막 유효 관측이 2초를 넘으면 후보를 해제한다. 재전송은 수명이나 절반 기준을 연장하지 않는다.
- `present`는 거리와 목표속도를 요구한다. `clear`는 해당 소스의 이벤트만 제거하며 거리·속도를 생략할 수 있다. `passed`는 확인된 통과를 의미하고 0 이하의 거리를 요구한다. 이탈이나 데이터 만료는 통과와 구분한다.
- `navigation` 결과에는 카메라별 상태, 제외 사유, 목표·예상·원래 로그에서 관측한 도달 거리와 원래 로그의 목표속도 초과 시간이 포함된다. 카메라 상한은 기존 모델 곡선 상한과 비교한다. 기존 제어 조건이 충족될 때만 `selected_candidate`를 기록한다. `--navigation` 생략 시 기존 JSONL 형식을 사용한다.

## 실제 플래너 연결과 입력 요건

`plannerd`는 새 주행 세션에서 `KovaParams`의 offroad 설정을 읽는다. 지원 차량의 종방향이 활성이고 옵션 `1`~`3`을 설정한 경우, 로컬 내비 어댑터가 발행하는 `kovaCameraEvents`를 선택적으로 읽는다. 기본값 `0`에서는 구독하지 않는다. 이 내부 주제는 별도 신뢰된 어댑터에서 경로·방향과 단일 지점 카메라를 확인한 뒤 쓰도록 정의했다. `verifiedSinglePoint`와 `roadMatch`가 모두 확인된 데이터만 고려한다. 배치 수신에 실패해도 일반 플래너 메시지 유효성에는 영향이 없다.

입력 어댑터는 `navcamd`(openpilot/kovapilot/navigation)다. 네트워크는 주행마다 열고(길안내 `kovaNavigation`은 늘 내보냄), 카메라 이벤트는 같은 주행 조건(종방향·옵션 1~3)일 때만 내보낸다. carrot 개조 TMAP(`com.skt.tmap.ku`, CarrotNavi 11.2.3.3740)의 WebSocket v2(TCP 7714, carrot `carrot_navi_api.md`)도 받는다: 28항목 목록 중 JSON `guidance_current`·`guidance_next`·`speed`·`route`·`navigation_status`·`lane_current`·`traffic_signal`·`crossroad`만 켜고(그림·지도 영상은 모두 끔, 1초마다 같은 값 다시 보내기), `speed`는 carrot `_apply_carrot_navi_speed`처럼 아래 7706 SDI 칸으로 옮겨 같은 규칙으로 고른다(방지턱 roadcate는 `lane_current.road_category`, 처음엔 carrot처럼 8). v2와 7706이 같이 오면 v2를 따르고 7706 카메라는 따로 쫓지 않는다(둘은 한 추적기를 같이 써 같은 카메라는 같은 id). v2도 Wi-Fi 서브넷 사설 주소만 받고, 다른 폰이 이미 붙어 있으면 거절한다. carrot의 옛 CarrotMan 방식과 같게 UDP 7705로 자기 주소를 알리고(연결 전 1초, 연결 후 앱 주소로 0.2초), 수정된 내비 앱이 UDP 7706으로 보내는 JSON의 `nSdiType`·`nSdiSpeedLimit`·`nSdiDist`·`nSdiBlockType`·`nSdiBlockDist`·`nSdiPlusType`·`nSdiPlusDist`·`roadcate`만 쓴다. Wi-Fi 서브넷의 사설 주소에서 온 것만 받고(Tailscale·루프백·공인 주소는 버림), 4초 동안 패킷이 없으면 연결이 끊긴 것으로 본다. carrot 기본값대로 고정·신호·구간 시작/끝·박스형(0·1·2·3·8), 후면(75·76, 통과 뒤 100 m 유지), 구간단속(블록 2·3 또는 4, 끝날 때까지 제한속도), 방지턱(22, roadcate>1, 35 km/h, 2 m 앞에서 끝)을 감속 대상으로 하고 이동식(7)은 '이동식 카메라 감속' 칸(`navigation.mobile_camera_slowdown`, 기본 끔)을 켰을 때만 고정식(0)과 똑같이 쓴다(같은 카메라 항목·같은 끝, 구간 블록 2·3 이면 구간; 끄면 지금처럼 쓰지 않음 — kova_mobilecam_1215, janpoo 12/15 07:46:12 'A'·08:48:34 '2. A'·09:31:09 '추천대로햐'). 앱이 연결돼 있지 않으면 순정 내비 경고를 쓴다: CAN `Navi_HU`(0x544) `SpeedLim_Nav_Clu`+`SpeedLim_Nav_Cam`, CAN-FD E-CAN `HDA_INFO_4A3` `SPEED_LIMIT`+`MapSource`==2. 순정 경고는 거리가 없어 carrot처럼 제한속도×6초를 가상 거리로 쓰고 경고가 끝날 때까지 유지한다. 가상 끝점은 경고가 처음 뜬 순간의 바퀴 주행거리에 고정돼 실제로 간 만큼 줄어든다. 이 거리는 추정이라 옵션(1~3)과 상관없이 받자마자 감속을 시작해 끝점 앞 여유(최소 20 m, 목표속도×2초)까지 목표속도에 닿게 짜고, 그 거리에 필요한 만큼만 최대 1.2 m/s²(carrot `AutoNaviSpeedDecelRate` 기본값)까지 감속한다. 앱 카메라는 지금처럼 크루즈 한도 0.5 m/s²와 옵션을 따른다. 순정 경고가 카메라 몇 m 앞에서 뜨는지는 문서·코드에 근거가 없다(carrot은 실제 거리를 가상 끝점+40 m 안에서만 잇는다). CAN-FD 차는 순정 구간단속도 쓴다(kova_stocksectfix_1208, janpoo 12/08 07:06:59·07:19:42): 앱이 그 순간 구간을 보내지 않으면(앱이 안 붙음·일시정지·경로 이탈·구간 줄 없음 모두) 같은 버스 `0x4B4` `POS_RANGE_AVG_SPEED`가 1~509인 동안 `HDA_INFO_4A3` `SPEED_LIMIT`(31~254, 30 이하면 끝, 0·255면 그대로)을 앱 구간과 같은 꼴(구간 안 거리 0, 제한속도 그대로 — carrot처럼 1.05를 곱하지 않음)로 보내 감속도 앱 구간과 같다. 앱 구간이 들어오면 그 순정 구간은 끝나고, 순정 구간이 끝날 때까지 다시 쓰지 않는다(앱 우선). `0x4B5`·`0x4DE`를 보내고 `0x4B9`가 없는 차(GV80 꼴)는 `0x4B4`를 구간으로 쓰지 않는다. 구간(앱·순정)에 제한보다 빠르게 들어가면 구간 안은 거리가 늘 0이라 다가가기를 시작한 뒤 지난 시간으로 카메라와 같은 램프(저크 0.6 m/s³로 시작·끝, 최대 1.2 m/s²)를 따라 제한까지 내리고, 같은 구간에서 제한이 바뀌거나 순정 구간이 앱 구간으로 넘어가면 그때 상한에서 잇는다(kova_sectentry_1208, janpoo 12/08 08:39:13 '1. B').

Section zone average, stage 1 = shown only (kova_sectionavgimpl_1213, janpoo 2026-12-13 10:05:12 '1. A 2.B 3. B 4.A 5.A 6.A 7.B'): navcamd counts the average of a section enforcement zone on every drive (`navigation/section_average.py`) and records it in `kovaNavigation.sectionAverage`; the comma screen shows it right of the limit display's place, one piece per line (kova_sectionfix_1214, janpoo 2026-12-14 00:42:17 '원래 설정 속도 옆에 표시되던 제한 속도 표시가 있고 그 옆에 표시해주자', 00:50:43 'A': the same place whether the limit display shows or not; on the comma four it fits within 112 px at 28-18 px, the widest piece breaking at its last space, else the line under the set speed as before), on the comma four clock page too (00:05:17 'c.A': the clock hides only while it overlaps them and route guidance goes below them, 00:19:27 'd.A'; only while the set speed number or the limit display shows, kova_sectionfix_1214_p2 05:27:32 'f.'; on the comma four without the black box, the set speed's drop shadow behind as the limit display has) and the KovaLink gateway sends `sectionAverage`, but nothing reaches the planner or the camera events, so the car keeps the limit cap as before (`applied` false). The zone is open while the CAN-FD stock navigation (`0x4B4` 1-509 with a `0x4A3` limit) or the app (a section reported inside it, block type 2 or 3, up to 50 km before its end — since kova_sectionfix_1214 ('a. A') its section event too, so the limit cap holds from the zone's start; cameras, rear cameras, speed bumps and the section start camera ahead (type 4 without a block) keep 5 km) says so; a gap (tunnel, app lost) is bridged by wheel distance while the app's remaining distance counted down stays above 150 m (10 min at most, 3 s without that distance), the car's 0 or the app's section stopping near its end is the end, and a limit change inside falls back to unknown. The average now is `0x4B4` / 1.03 (the cluster speed basis, about 3 % above GPS on the IONIQ 9), else the comma's own count from a seen start (vEgo distance x 1.011), else unknown; the app's average fields are recorded only. The target average is the limit - 2 and the target speed remaining / (zone length / target average - elapsed), within [limit x 0.8, min(set speed, limit + 20)] ('cannot meet' below that; once the time for the target average is used up — slower so far, so any speed keeps the average under it — the upper bound and 'ok', kova_sectionfix_1214 'b. A'), or without the start or the remaining distance max(lower, target average - 5) while the average is above the target average, else the limit; recomputed every second, 1 km/h at most every 2 s. Stage 2 (lowering) and stage 3 (raising with + once) are planned separately; neither runs now.

구간 평균, 1단계 = 보기만(kova_sectionavgimpl_1213, janpoo 2026-12-13 10:05:12 '1. A 2.B 3. B 4.A 5.A 6.A 7.B'): navcamd 가 주행마다 구간단속 평균을 세어(`navigation/section_average.py`) `kovaNavigation.sectionAverage` 에 적고, 콤마 화면은 제한 표시 자리 오른쪽에 조각마다 한 줄로 쌓아(kova_sectionfix_1214, janpoo 2026-12-14 00:42:17 '원래 설정 속도 옆에 표시되던 제한 속도 표시가 있고 그 옆에 표시해주자', 00:50:43 'A' — 제한 표시가 없어도 같은 자리, 콤마 four 는 112 px 안 28~18 px, 가장 긴 조각은 마지막 빈칸에서 나눔, 그래도 안 되면 예전처럼 설정 속도 밑 한 줄) 보이고 콤마 four 시계 화면에도(00:05:17 'c.A', 시계는 그 줄과 겹칠 때만 숨고 길 안내는 그 밑 00:19:27 'd.A' — 설정 속도 숫자·제한 표시가 보일 때만, kova_sectionfix_1214_p2 05:27:32 'f.' · 콤마 four 는 까만 상자 없이 제한 표시처럼 설정 속도 그림자), KovaLink 게이트웨이는 `sectionAverage` 를 보낸다. 플래너·카메라 이벤트로는 아무것도 가지 않아 차는 지금처럼 제한 상한만 건다(`applied` 늘 false). 구간 = CAN-FD 순정 내비(`0x4B4` 1~509 + `0x4A3` 제한) 또는 앱(구간 안 블록 2·3, 끝 50 km 앞부터 — kova_sectionfix_1214('a. A') 부터 구간 이벤트도 그래서 구간 시작부터 제한 상한, 카메라·뒤 카메라·방지턱·구간 시작 카메라 다가감(블록 없는 4)은 5 km 그대로)이 말하는 동안. 끊김(터널·앱 끊김)은 앱 남은 거리를 바퀴 거리로 줄여 150 m 넘게 남은 동안 이어 세고(10분까지, 남은 거리 없으면 3초), 차 0 이나 앱 구간이 끝 근처에서 그치면 끝, 구간 안 제한이 바뀌면 모름. 지금 평균 = `0x4B4` ÷ 1.03(계기 속도 기준, 아이오닉 9 에서 GPS 보다 약 3 % 높음) → 없으면 시작을 본 콤마 셈(vEgo 거리 × 1.011) → 모름, 앱 평균 칸은 기록만. 목표 평균 = 제한 − 2, 목표 = 남은 거리 ÷ (구간 길이 ÷ 목표 평균 − 지난 시간), [제한 × 0.8, min(설정, 제한 + 20)] 로 묶음(밑이면 '못 맞춤', 목표 평균의 시간을 이미 다 썼으면 — 지금까지 천천히 와서 어떤 속도로도 평균이 안 넘으면 — 위 상한·ok, kova_sectionfix_1214 'b. A'), 시작이나 남은 거리를 모르면 평균이 목표 평균보다 높을 때 max(하한, 목표 평균 − 5) 아니면 제한. 1초마다 다시 셈, 2초에 1 km/h 안쪽. 2단계(낮춤)·3단계(+ 한 번으로 올림)는 따로, 지금은 둘 다 안 돈다.

유효 카메라 상한은 플래너의 추가 크루즈 감속 후보로 들어간다. 기본 플래너의 선행차·모델 후보와 최소 가속도를 비교하며, 카메라만으로 정차 상태를 만들지 않는다. 기존 감속률과 jerk 한계를 적용한다. 페달·CANCEL·강제 감속에는 기존 경로를 적용한다. 확인된 통과는 프로필별 복귀를 사용하고, 만료로 사라진 상한은 일반 크루즈 jerk 한계 내에서 해제한다. 실제 도달 거리에는 기존 플래너·차량 감속 한계가 영향을 준다.

실시간 모드에서는 카메라 메시지 사이의 남은 거리를 최근 CAN 차량 속도로 보정한다. 원본 거리와 시각은 그대로 사용해 만료와 입력 충돌을 확인한다. 속도 이력이 끊기면 원본 거리를 사용하며, 보정 거리가 0이 돼도 통과로 처리하지 않는다. 감속 시작에 쓰는 이동 거리는 기존 크루즈 감속·jerk 한계, 크루즈 응답 시간, 차량 액추에이터 지연을 반영한다. 거리와 응답의 보정값은 플래너 계산용이며 목표속도 도달 성능은 실제 차량에서 따로 검증한다.

현재 코드는 수신·플래너 경로까지 포함한다. 사용 가능한 순정 CAN 또는 외부 앱의 런타임 발행자는 실제 로그에서 카메라 귀속과 통과 판정을 검증한 뒤 연결한다. 기존 일반 제한속도나 회전 안내만으로 단속 이벤트를 만들지 않는다. 배포 및 차량 활성화는 별도 검증 단계다.

## 앞차 없을 때 설정 속도까지 올림

`kovapilot/longitudinal/free_accel.py`(janpoo 2026-12-02). 앞차가 없고 모델이 속도만 유지할 때 모델 후보 하나만 설정 속도 쪽으로 올린다. 크루즈 후보는 그대로 최솟값에 있어 설정 속도를 넘지 않는다. 크루즈 켜짐·대기·SET 조건은 바꾸지 않는다.

- 안 올리는 까닭(하나라도 있으면 그 칸에서 바로 모델 값): 모델이 0.3 m/s²보다 세게 줄이거나 서자고 함, 모델 속도 계획이 6초 안에 시속 3 넘게 낮음, 앞차, 커브·속도 캡·차로 변경, 내비 다음 회전이 지금 속도로 12초 안, 초속 3 m 아래.
- 올림: 3초 기다린 뒤 1~4칸 1.0·0.7·0.55·0.45 m/s²(12/07 kova_accelup_1207, 전 빠름 0.8·보통 0.5·느긋 0.3·4칸 0.3), 저크 0.6 m/s³, 설정 속도까지 남은 만큼은 2초 안에 줄여 설정에서 멈춘다. 내비 안내와 관계없이 같다(12/07 kova_accelup_push_1207, janpoo 13:51 '칸별 가속 관련은 굳이 네비랑 상관 없잖아?', 14:01:23 정할 것 5 = A).
- 내비 안내(1초 안 `kovaNavigation`, 출처 `kovaNaviV2`, 길 안내 중, 경로 이탈 아님, 지금 안내점 있음)는 위 '내비 다음 회전이 12초 안' 까닭에만 쓴다. 안내가 없으면(안내 안 켬, 앱 안 붙음 또는 옛 UDP 앱만, 안내점이 4초 넘게 안 옴, 경로 이탈, `kovaNavigation` 없음 또는 1초 넘게 오래됨) 그 까닭이 안 생길 뿐 올림은 같다. 12/02(kova_cruiseplan2_1202·kova_cruisefix3_1202)부터 12/07까지 있던 '안내 없으면 5초 기다림·세기 절반·초당 0.15 m/s² 넘지 않게 키움·설정 시속 5 안에서 줄임'과 안내 판정 1초 버팀·올리는 중 판정이 바뀔 때 초당 0.15 m/s²로 옮김은 없앴다.
- 신호등·교차로 거리: 앱의 `traffic_signal`·`crossroad` 항목(보일 때 `distance_m`)을 받아 `kovaNavigation.trafficSignalDistanceM`·`crossroadDistanceM`에 기록한다(4초 안 값, 받은 뒤 바퀴 거리로 줄임, 없으면 -1). 기록만 하고 올림 판단이나 다른 제어에는 쓰지 않는다. 실제 주행에서 얼마나 오는지 잰 뒤 따로 정한다.
