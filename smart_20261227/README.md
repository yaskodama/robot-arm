# DOFBOT で立方体 2 個を台へ（2026-12-26〜27 の実験）

Xinu 上の DOFBOT（6 軸アーム、板 192.168.3.101）を、手首のカメラと LLM の助言で動かし、立方体 2 個（青→緑）を台に載せた実験のプログラム一式。
結果のまとめ: https://kodama-lab.com/robotarm/cube2cam.html （ページの元は ../site_robotarm/）

- `smart6.py` … 本体。手首カメラで探す→つかむ→台へ置く→確かめる。迷ったら LLM（claude-sonnet-5-5）に文字と数値だけを送って助言をもらう。API キーは環境変数 `ANTHROPIC_API_KEY`。
- `learn.json` … 前回うまくいった位置の記憶（台・各立方体）。
- `armlib.py`, `detect.py`, `fit*.py` … 関節の計算、色の検出、カメラの較正。
- `camview*.html`, `live_cg*.html`, `monitor.html` … ライブ表示（カメラ 3 台・CG）。
- `../handtrack_20261227/` … 人の手の動きの解析（MediaPipe を headless Chrome で手元実行）。

録画（顔が写っている）はリポジトリに入れていない。
