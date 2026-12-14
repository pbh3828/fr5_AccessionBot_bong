float32[4] source_ml   # 원료 남은 양 R, B, Y, W
float32[4] mix_ml      # 섞는 튜브에 들어간 양 R, B, Y, W
float32 mix_total_ml   # mix_ml 합
string funnel_at       # MIX, FUNNEL_SLOT, GRIPPER
string rod_at          # ROD_SLOT, MIX, GRIPPER
string held            # 그리퍼가 든 물체(슬롯 이름 또는 FUNNEL, ROD), 없으면 ""
