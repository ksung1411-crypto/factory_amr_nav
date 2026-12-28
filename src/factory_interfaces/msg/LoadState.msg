# LoadState: 하중 노드 → 속도 제한, 웹 관제 (2 Hz + 상태가 바뀔 때 즉시)
# 원본: docs/INTERFACES.md (바꿀 때 둘 다 고칠 것)

std_msgs/Header header          # stamp = 이 판단을 낸 시각 (기록·로그 대조용, 만료 판단에는 안 씀 → 6.4)
uint8 STATE_EMPTY=0             # 빈차: 포크에 붙은 팔레트 없음
uint8 STATE_LOADED=1            # 적재: 팔레트가 붙었고 하중을 앎
uint8 STATE_UNKNOWN=2           # 측정 불가: 붙었는데 하중을 모름, 또는 입력이 없음
uint8 state
string pallet                   # 붙은 팔레트 이름 (pallet_<색>_<세대>), 빈차면 ""
float32 load_kg                 # [kg] 팔레트 질량 + 상자 질량 합. 빈차 0, 측정 불가 -1
string reason                   # 측정 불가 사유 (화면 표시용), 그 외 ""
