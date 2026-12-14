float32[4] add_ml             # 더할 양 R, B, Y, W (1mL 미만은 0)
float32[4] composition        # 목표 조성 c (R, B, Y, W)
float32 total_ml              # 처음 20, 보정 V'
float32 predicted_delta_e     # 처음 부피의 예측 ΔE. 보정이면 -1
bool feasible                 # false면 따르지 않고 불합격
string reason                 # feasible=false의 사유
