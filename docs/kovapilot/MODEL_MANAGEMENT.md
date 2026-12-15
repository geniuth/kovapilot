# 모델 관리

## 저장 구조

Git에는 모델 본문이 아니라 Git LFS 포인터가 저장된다. 포인터는 표준 버전 문자열, SHA-256 OID, 파일 크기를 포함한다. 실제 객체는 `.git/lfs/objects/<2>/<2>/<sha256>`에 캐시되고 `lfs.py`가 다운로드·해시 검증·materialize를 담당한다.

저장소 역할은 다음과 같이 분리한다.

- GitHub `kovapilot`: 소스와 LFS 포인터
- `commaai/openpilot-lfs`: 순정 객체의 공개 다운로드 원본. 업로드 대상이 아니다.
- `KOVAPILOT_LFS_BUCKET`: 향후 커스텀 객체의 다운로드 fallback 및 유일한 업로드 대상

현재 `.gitattributes`는 ONNX, 일부 tinygrad PKL, NPZ와 UI 자산 등도 LFS로 관리한다. 따라서 모델 파일만이 아니라 새 LFS 대상 파일 전체가 같은 정책을 따른다.

## 환경 변수

| 변수 | 의미 | 기본값 |
|---|---|---|
| `OPENPILOT_LFS_BUCKET` | 순정/기본 다운로드 버킷 | `commaai/openpilot-lfs` |
| `KOVAPILOT_LFS_BUCKET` | 커스텀 다운로드 fallback 및 업로드 버킷 | 미설정 |
| `HF_TOKEN` 또는 `HUGGING_FACE_HUB_TOKEN` | 커스텀 업로드 토큰 | 미설정 |
| `HF_HUB_DISABLE_IMPLICIT_TOKEN` | `1`이면 로컬 HF 토큰 자동 사용 금지 | 미설정 |
| `GIT_LFS_SKIP_PUSH` | 긴급 상황에서 pre-push LFS 처리를 명시적으로 생략 | 미설정 |
| `GIT_LFS_SKIP_SMUDGE` | checkout 시 객체 materialize 생략 | 미설정 |

`OPENPILOT_LFS_BUCKET`은 기존 설정과 호환되는 다운로드 원본 선택 변수다. 원본 저장소 보호를 위해 업로드에는 사용하지 않는다.

## 설치와 다운로드

Linux/WSL2 또는 macOS 저장소 루트에서 다음을 실행한다.

```bash
./lfs.py install
./lfs.py pull
```

`install`은 시스템 `git-lfs` hook을 프로젝트의 `lfs.py` hook으로 바꾸고 filter-process를 설정한다. `pull`은 인덱스의 포인터를 읽어 순정 버킷에서 먼저 다운로드하고, 객체가 없고 `KOVAPILOT_LFS_BUCKET`이 설정되어 있으면 커스텀 버킷을 시도한다. 다운로드 후 크기와 SHA-256이 포인터와 일치해야 캐시에 반영된다.

현재 `lfs.py`는 POSIX `fcntl`을 사용하므로 Windows PowerShell에서 직접 실행하지 말고 WSL2에서 실행한다.

## Push 정책

pre-push는 이번 Push에 새로 도달 가능한 LFS 포인터만 조사한다.

1. 모든 객체가 `OPENPILOT_LFS_BUCKET`에 존재하면 업로드와 HF 로그인을 건너뛰고 Git Push를 계속한다.
2. 원본에 없는 객체가 있고 `KOVAPILOT_LFS_BUCKET`이 설정되어 있으면 그 객체만 커스텀 버킷에 업로드한다.
3. 원본에 없는 객체가 있는데 커스텀 버킷이 없으면 깨진 포인터의 Push를 막고 설정 방법을 출력한다.
4. 업로드 전 로컬 객체의 크기와 SHA-256을 다시 검증하고, 업로드 후 원격 크기를 확인한다.

커스텀 버킷이 준비된 뒤에만 다음을 설정한다.

```bash
export KOVAPILOT_LFS_BUCKET='<USERNAME>/kovapilot-lfs'
export HF_TOKEN='<write-token>'
git push origin <branch>
```

토큰을 저장소 파일이나 `.env` 커밋에 넣지 않는다. 일반 소스 변경 Push에는 `KOVAPILOT_LFS_BUCKET`과 토큰이 필요 없다.

## 장애 복구

- 파일이 작은 텍스트 포인터로 남음: `./lfs.py pull`을 다시 실행한다.
- `LFS object ... was not found`: `OPENPILOT_LFS_BUCKET` 값과 커스텀 버킷 이름을 확인한다.
- `new LFS objects ...`: 커스텀 버킷을 만들고 환경 변수를 설정하거나, 의도하지 않은 LFS 파일을 커밋에서 제거한다.
- 401/403: 커스텀 버킷에 대한 write 권한과 `HF_TOKEN`을 확인한다.
- 해시 불일치: 해당 `.git/lfs/objects` 객체를 제거한 뒤 pull한다. 포인터 OID를 임의로 수정하지 않는다.
- 시스템 `git-lfs` hook이 실행됨: `./lfs.py install` 후 `git config --get filter.lfs.process`와 `.git/hooks/pre-push`를 확인한다.

실제 업로드는 버킷과 인증 정보가 준비된 경우에만 수행한다.

## Big model (eGPU): one NaN frame held / 큰 모델 NaN 한 장 참기 (kova_bigmodelnan_1213)

When the big (eGPU) model gives a frame whose outputs are not finite, modeld no longer switches to the small model at once
(`openpilot/kovapilot/models/output_hold.py`). After every good frame the model's memory (the image, desire and feature queues,
about 9.9 MiB) is copied into buffers of its own on the eGPU, queued behind the frame with no wait, together with the host desire
record. A NaN frame is left out (no modelV2 for 50 ms) and the memory goes back to the last good frame, the big model going on,
when the frame before was good, the last good frame is at most 100 ms old, the copy is finite, the rollback works and no NaN was
held in the last 60 s of this ignition; otherwise, and for every other error (USB error word, timeouts), the small model takes
over as before ('Big Model Failed', 3 s). Each held or switched NaN frame leaves one `kova_bigmodelnan held|switch {...}` line in
the qlog (errorLogMessage: NaN/inf counts, the first 8 bad output places and their slice names, broken memory counts, the last
eGPU temperature/power and its age, whether the SMU was read in that frame, the run time, the USB error word, the reasons).
`chestnutGpuState` (eGPU temperature, power, clock, usage, fan; read from the SMU every 10 s, sent at 10 Hz) is now kept in
the rlog (not the qlog). loggerd takes the service table from the build, so the comma logs it after its next build.

큰 모델(eGPU)이 한 장 NaN(또는 무한대)을 내면 바로 작은 모델로 바꾸지 않는다. 정상 장마다 모델 기억칸(영상·desire·특징 대기열,
약 9.9 MiB)을 eGPU 안 여분 버퍼에 복사해 두고(장치 큐에 넣기만, 기다림 0) 호스트 desire 기록도 저장한다. NaN 장은 ⓐ 앞 장 정상
ⓑ 직전 정상 100 ms 안 ⓒ 저장본 유한 ⓓ 되돌리기 성공 ⓔ 이 시동에서 앞서 참은 NaN 뒤 60초 지남이 다 맞으면 안 보내고(50 ms 한 장 빠짐)
기억칸을 되돌려 큰 모델을 계속 쓴다. 하나라도 안 맞거나 NaN 아닌 오류(USB 오류 칸·시간 초과)면 지금처럼 작은 모델('Big Model Failed',
3초 뒤 꺼짐). 참을 때·바꿀 때마다 qlog(errorLogMessage)에 `kova_bigmodelnan held|switch {...}` 한 줄(NaN·무한대 개수, 처음 깨진 자리 8개와
출력 칸 이름, 기억칸 깨짐 개수, eGPU 온도·전력 마지막 값과 몇 초 전인지, 그 장에 SMU 읽기를 했는지, 실행 ms, USB 오류 칸, 까닭). eGPU
온도·전력(`chestnutGpuState`, SMU 10초마다 읽고 10 Hz 보냄)은 이제 rlog 에 남는다(qlog 에는 없음). loggerd 는 빌드 때의 서비스 표를
쓰므로 콤마에서 다음 빌드 뒤부터 기록된다.

### The check of a held frame in one read / 참는 장 검사 한 번 읽기 (kova_modelholdfast_1215)

On 12/15 07:57 (IONIQ 9) a held NaN frame took 246 ms (`hold_ms`): modeld stood 0.34 s, 4 camera frames were dropped
(frameDropPerc 1.95 %) and 'Driving Model Lagging' disabled. The checks of a NaN frame waited for the eGPU three times (memory
count, copy count, count after the rollback), each through a copy tinygrad scheduled and linked anew, and the count and rollback
programs ran for the first time there. Now the three counts and the rollback are queued behind each other and read back once
through a copy compiled when the backup is made, and every program runs once then (off the frame loop). The rule (a)-(e), the
60 s and the rollback are the same. The line now has `reads` (device reads in the check) and `t_ms` (count, restore, recheck,
read: the time of each step) before `hold_ms`.

12/15 07:57(IONIQ 9) 참은 NaN 장 검사가 246 ms(`hold_ms`) 걸려 modeld 가 0.34초 멈추고 카메라 4장을 버려(frameDropPerc 1.95 %)
'Driving Model Lagging' 으로 꺼졌다. 검사가 eGPU 를 세 번 기다렸고(기억칸 세기·저장본 세기·되돌린 뒤 세기, 매번 새로 짜는 복사),
세기·되돌리기 프로그램도 그 장에서 처음 돌았다. 이제 세 세기와 되돌리기를 큐에 잇달아 넣고 한 번에 읽으며(저장본 만들 때 짠
복사), 모든 프로그램은 켤 때 한 번 미리 돈다. 규칙 ⓐ~ⓔ·60초·되돌리기는 그대로. 글에 `reads`(검사 중 읽기 횟수)·`t_ms`(count·
restore·recheck·read 단계별 ms)가 `hold_ms` 앞에 붙는다.
