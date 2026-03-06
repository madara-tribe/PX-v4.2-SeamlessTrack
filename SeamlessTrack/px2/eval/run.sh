# CSV のみ (基本)
python3 evaluate_tracking.py \
  --csv detect_20260305_013233.csv


# 出力先を指定
python3 evaluate_tracking.py \
  --csv detect_20260305_013233.csv \
  --out .

# 閾値を変更
python3 evaluate_tracking.py \
  --csv             detect_20260305_013233.csv \
  --thresh_det_rate 0.9 \
  --thresh_lost     1   \
  --thresh_acc      70

