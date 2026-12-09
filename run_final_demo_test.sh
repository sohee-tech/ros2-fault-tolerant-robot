#!/bin/bash
# 최종 시연 시나리오 자동 검증 (Gazebo + 실제 LiDAR 고장 + Safe Resume + 웹 모니터 + 실제 브라우저 푸시 알림)
#   정상 주행 -> LiDAR 고장 -> 안전 정지 -> 관리자 알림(웹 + 백그라운드 푸시) -> 정상화 -> Safe Resume -> 재개
#   -> Nav2 자동 복구 -> 배송 완료.  결과: results/final_demo_summary.json, 스크린샷 results/final_demo/
# 푸시는 Mozilla 푸시 서버를 거치므로 인터넷 연결이 필요하다. 먼저 ./setup_web_monitor.sh --test
source ~/capstone_fault_ws/env.sh
LOG=~/capstone_fault_ws/logs; STAMP=$(date +%Y%m%d_%H%M%S); mkdir -p "$LOG"
setsid ~/capstone_fault_ws/run_nav2.sh gui:=false dashboard:=false mission_config:=nav2_mission_recovery.yaml "$@" > "$LOG/sim_$STAMP.log" 2>&1 &
SIM=$!
cleanup() {
  kill -INT -- -$SIM 2>/dev/null
  for _ in $(seq 20); do pgrep -g $SIM >/dev/null || break; sleep 0.25; done
  pgrep -g $SIM >/dev/null && kill -KILL -- -$SIM 2>/dev/null
  rm -f ~/capstone_fault_ws/.run/sim_$SIM.pgid
}
trap cleanup EXIT
sleep 12
~/capstone_fault_ws/.venv_web/bin/python -m fault_web.final_demo_test 2>&1 | tee "$LOG/final_demo_test_$STAMP.log"
exit ${PIPESTATUS[0]}
