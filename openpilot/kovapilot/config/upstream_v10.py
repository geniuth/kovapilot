"""KOVA kova_up10_1215: comma openpilot 1.0 behaviours kept off. The sleep detection: decided (janpoo 12/16 07:04:16 '졸음감지만 따르지 말고
진행하자'). The others: janpoo 07:14:19 '2번' (follow 1.0) and 07:23:53 ('… 목적이 충돌하거나 판단이되지 않는 것은 나한테 물어봐') — each of
them moves our own tests (kova_up10_1215 RESULT2), so it stays at the master-jh feel until janpoo answers. One line turns one on; nothing else
reads a setting, and the comma 1.0 code under each stays as comma wrote it. KOVA: 졸음 감지는 꺼 둠(정함), 나머지는 우리 시험과 부딪혀 여쭤 볼
때까지 지금 느낌 — 켜려면 그 줄만 True.
"""

# comma always-on sleep detection (#39517 'Sleep Detected' also while not engaged) and the lockout after 15 sleep alerts
# (#39584 'Unavailable Until Restart'). Off: driver monitoring as in master-jh. KOVA: 늘 켜진 졸음 감지·15번 잠금(끔 = 지금처럼).
DM_ALWAYS_ON_SLEEP = False
DM_SLEEP_LOCKOUT = False

# asked 1: comma AccelBoost (#39248, #39440: standard +0.15 m/s^2 and 10 % of the model's acceleration on a clear road, aggressive +0.3 and 20 %).
# Off: the master-jh aggressive boost (+0.1 m/s^2). KOVA: 빈 길 가속 올림(끔 = 옛 공격 +0.1).
# On since geniu 2026-12-17 (12/16 drive: still slow to accelerate with no lead; '순정버전하고 똑같이 세팅해줘', '빈 길 가속까지 순정').
ACCEL_BOOST = True

# geniu 2026-12-17 (with ACCEL_BOOST, '빈 길 가속까지 순정'): comma 1.0 has no free road raise; the clear road acceleration is the
# model's plus AccelBoost. On: our free road raise (kovapilot/longitudinal/free_accel.py: 3 s wait, then 0.6 m/s^3 up to 1.0 / 0.7 /
# 0.55 / 0.45 m/s^2 towards the set speed) stays off. Off: as master-jh. KOVA: 빈 길 올림(3초 대기 뒤 천천히) 끔 = 콤마 1.0 처럼.
NO_FREE_ROAD_RAISE = True

# asked 2: comma relaxed gap 1.45 s like standard (#39440). Off: ours, relaxed 1.75 s (2.0 / 1.75 / 1.45 / 1.25 for the four levels).
# KOVA: 여유 간격 1.45초(끔 = 우리 1.75초).
GAP_RELAXED_145 = False

# asked 3: comma 'force small model' (b4d203e31). Off: the big (eGPU) model when it is there, as master-jh (janpoo 12/07 10:17 '안 따름').
# KOVA: 작은 모델 강제(끔 = 큰 모델 그대로). 켜면 test_onroad 의 큰 모델 시험 둘도 건너뜀.
SMALL_MODEL_FORCED = False

# asked 4 (followed, no switch): comma lead prediction blending in the MPC (#39445, #39525: the model's lead acceleration mixed into
# the radar lead when modelProb > 0.5, back to radar when it must brake hard) runs as comma wrote it - janpoo 12/16 08:45:19 '4.켬',
# asked again (RESULT4: our early approach also acts at the end of the stock 'lead brakes 80->0 at 5 m/s^2' maneuver), 13:02:16 '일단
# A로 하고 주행 후에 개선할께' (kova_up10_1215 5부); test_lead_approach checks that scene by its hardest braking and its gaps.
# KOVA: 앞차 예측 섞기 따름(스위치 없음) — 급제동 장면은 가장 센 제동·간격으로 지킴.

# asked 5 (followed, no switch): comma braking down to -1.2 m/s^2 while the driver is unresponsive or on a soft disable (#39574,
# forceDecel) runs as comma wrote it - janpoo 12/16 09:20:35 '5. a' (kova_up10_1215 4부). Our driver monitoring off still gives no
# forceDecel from the monitoring (kovapilot/addon/controlsd.py no_response_force_decel). KOVA: 반응 없는 운전자 제동 -1.2 따름(스위치 없음).

# asked 6 (followed, no switch): comma cruise accel from the predicted speed without the 1 s smoothing (#39589), and our speed caps and
# lane change raise by the same rule - janpoo 12/16 09:20:35 '6. a' (kova_up10_1215 4부). KOVA: 크루즈 가속 예측 속도·부드럽힘 없음(따름).

# asked 7 (followed, no switch): comma lane change counts only steering presses that start after engaging (#39549) - janpoo
# 12/16 08:45:19 '7.켬' (kova_up10_1215 4부); desire_helper.py has comma's line again. KOVA: 맞물린 뒤 누른 핸들만 차선 변경 시작(따름).
