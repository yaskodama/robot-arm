# Robot Arm Simulator × Xinu/AIPL

6軸ロボットアームの 3D シミュレータ。各支点のモータを **Xinu 上の AIPL** からのメッセージで駆動する。
実機 Xinu が無くても、AIPL ランタイム(Py-I)を常駐させた「ソフト Xinu」で動く（実機 Xinu と同一の
`/actor/load`・`/actor/send` プロトコル。`--xinu HOST:PORT` で実機へ切替可能）。

## 起動

```bash
python3 soft_xinu.py            # → http://127.0.0.1:8020/
# 実機 Xinu を駆動する場合:
python3 soft_xinu.py --xinu 192.168.3.52:80
```

> 依存: Python 3、Three.js(CDN, 要ネット)。AIPL ランタイム(Py-I)はリポジトリ外の
> `abclcp-project/src/python-aipl` を参照する（`soft_xinu.py` 冒頭の `REPO` を環境に合わせて調整）。

## 画面（上中央のプルダウンで切替）

### 🦾 アーム単体シミュレータ (`/`)
- 6軸アーム(base/shoulder/elbow/wristPitch/wristRoll/wristYaw) + グリッパ。各支点 = AIPL の `Motor` アクター。
- 7 環境 `arm/*.abcl`（home_wave / pick_place / stacking / palletize / sort_color / draw_circle / weld_seam）。
  画面内のエディタで AIPL を編集→即再プログラム可能。
- 手先(エンドエフェクタ)カメラの映像を右上に PiP 表示。

### 🚛 4輪ロボット 視覚航法ゴミ収集 (`/rover.html`)
- **車輪×4・カメラ×1・関節×7 = 計 12 個の Xinu ノード**。各ノードが独立した AIPL プログラム。
- **移動は手先カメラの映像で行う**: 手先カメラを描画→画素分類→ヒストグラムを cam Xinu が解析し操舵を算出。
- 走行中はアームを下げ前方を注視。**止まらず走りながら**アームでゴミを掴み、後部ビンへ集める。
- 各アーム関節 `arm/rover_jN.abcl` / `rover_grip.abcl` はフェーズ別の目標角を持つ独立プログラム。

## 構成

| ファイル | 役割 |
|---|---|
| `index.html` | 画面A: アーム単体 3D シミュレータ + 手先カメラ |
| `rover.html` | 画面B: 4輪ロボット 視覚航法ゴミ収集 |
| `soft_xinu.py` | ソフト Xinu(Py-I 常駐) + 実機 Xinu プロキシ + 各種エンドポイント |
| `arm/*.abcl` | アーム単体 7 環境の AIPL プログラム |
| `arm/rover_*.abcl` | ローバーの車輪/カメラ/各関節 Xinu の AIPL プログラム |
| `NEXT_SESSION.md` | 設計・落とし穴・次の一手の詳細ハンドオフ |
