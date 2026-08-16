# 自定义消息：数学题识别与计算结果
# 由 recognizer_node 发布，result_subscriber 订阅
string expression     # 原始数学表达式（OCR 识别结果），如 "12×4-132÷3"
string result         # 自动计算的结果，如 "4"（整数不显示小数点）
float64 confidence    # OCR 识别置信度，取值范围 0.0 ~ 1.0
