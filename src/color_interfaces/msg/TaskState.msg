string state             # 현재 상태 (IDLE, SELF_CHECK, ... , STOPPED, WAIT_OPERATOR)
string prev_state        # 직전 상태
string run_id            # 조색 1회 id (YYYYMMDD-HHMM). IDLE이면 마지막 값
uint8 round              # 0 = 처음, 1~ = 보정 단계
uint8 max_corrections    # 설정값 (1 또는 3)
uint16 last_code         # 최근 결과 코드, 없으면 0
string message           # 상태 줄 세부 문구
ColorReading target      # 목표 측정값
ColorReading result      # 마지막 결과 측정값
float32 delta_e          # 마지막 ΔE, 없으면 -1
bool passed              # REPORT에서만 의미
string fail_reason       # 불합격 사유, 없으면 ""
