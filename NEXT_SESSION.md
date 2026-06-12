# Robot Arm Simulator — Xinu/AIPL モータ制御 (ハンドオフ)

ドローン 3D シミュ (lecture.site44.com/drone/) と同様の作りで、**6軸ロボットアーム**を
Three.js で 3D 表示し、**各支点のモータを Xinu 上の AIPL から送るメッセージで駆動**する。
実機 Xinu が無くても **ソフト Xinu**（Py-I ランタイムを常駐させた Python サーバ）で今すぐ動く。

## 起動
```bash
cd ~/projects/robot-arm
python3 soft_xinu.py            # → http://127.0.0.1:8020/
# 実機 Xinu を叩く場合:
python3 soft_xinu.py --xinu 192.168.3.52:80
```
ブラウザで開く → 左パネルで環境（AIPL プログラム）を選択。`?env=pick_place` で deep-link 可。

## 画面（プルダウンで切替）
2 画面構成。各ページ上中央の `<select id="screen">` で遷移（`location.href`）。
- **画面A `/` (index.html)** — アーム単体シミュ + 手先カメラ PiP。7環境(arm/*.abcl)。
- **画面B `/rover.html`** — 4輪ロボット **視覚航法**ゴミ収集。**12 Xinu ノード**を soft_xinu が常駐:
  **車輪×4 (wheel0..3)** + **カメラ×1 (cam)** + **関節×7 (j0..j5, grip)**。各ノード=独立した AIPL。
  - **移動は手先カメラ映像で行う(視覚航法)**: ブラウザが手先カメラを RenderTarget(128×72)に描画→
    画素読出し→彩度/明度で「ゴミ画素」を分類→16×6 ヒストグラムを cam Xinu に渡す。cam Xinu
    (`arm/rover_cam.abcl`)が列重心→steer、下段中央量→ready(把持開始) を算出。**走行中はアームを下げ
    前方注視**(phase0=SCAN, j1≈78)、カメラは `aimNavCamera()` で rover 前方下を向く(layer 分離で
    手先カメラに車体は映さない=純粋な路面+ゴミの視界)。
  - **アーム各関節 = 個別 Xinu でプログラム可能**: `arm/rover_j0..j5.abcl`/`rover_grip.abcl`。各 `Joint`
    が `set_phase(ph)`→自分のフェーズ別目標角(if ラダー=その関節のプログラム)→`tick()` で追従。
    把持サイクルは phase 1..7、ブラウザが指揮(phase をブロードキャスト)。
  - エンドポイント: `/api/rover/load`(12ノード起動) `POST /api/rover/drive`{grid,cols,rows,speed,phase}
    (cam解析→4輪set_v/tick→7関節set_phase/tick を1往復で)`/api/rover/reset`。
  - 車体姿勢は4輪 v から差動運動学で積分。操舵符号 `STEER_SIGN=-1`(画像右=車体右、検出ゴミへ転舵)。
  - **移動しながら収集(止まらない)**: DRIVE は止まらず巡航(0.6×)、低い前方姿勢の gripper の届く範囲
    (GRAB_R=4.2)にゴミが入ると PICK へ移行し**低速(0.3×)で走り続けながら**把持→持上→ビン投入→DRIVE。
    PICK 中は `nav=0` で直進(手先カメラが手元を向くので操舵は無効化)、DRIVE 中のみカメラ操舵。
  - 把持は近接(world)で対象を掴み、立下り(ビン上)で回収+ビン積み。
  - ★旧 `arm/rover_arm.abcl`(単一アームノード版)は未使用だが温存。

## 構成
- `index.html` — Three.js r134。6軸アーム = 入れ子 pivot による順運動学(FK)。手先(pivWy)に
  カメラを子付けし scissor ビューポートで右上に PiP(EEF-CAM)。レンズ筐体は layer1 で自映り除外。
  - 関節 j0=base(yaw) / j1=shoulder / j2=elbow / j3=wristPitch / j4=wristRoll / j5=wristYaw + grip
  - 描画は 60fps、AIPL へは ~14 step/s でポーリング。関節は JS 側でスルーレート補間。
  - グリッパ「磁石」物理: grip 立ち上がりで先端にワーク生成→把持、立ち下がりで支持面にスナップ落下。
    → pick&place=整列 / stacking=塔 / palletize=格子 / sort=2山 が自動で成立。
  - draw_circle / weld_seam は先端軌跡を Line で描画。
- `soft_xinu.py` — ブリッジ兼「ソフト Xinu」。
  - **実機 Xinu と同一プロトコル**: `POST /actor/load`（AIPL ソース）, `GET /actor/send?to=NAME&m=METHOD&arg=N`
  - 便宜 API: `/api/envs` `/api/src?env=` `/api/load?env=` `/api/step`（tick→6関節+grip を JSON）`/api/reset`
  - soft モード: Py-I (`src/python-aipl`) を **常駐**させ、アクタースレッドを生かしたまま外部から同期呼び出し。
  - xinu モード: `aipl2c --xinu-jit` で C 化→実機 `/actor/load` に POST、`/actor/send` を素通し。
- `arm/*.abcl` — 環境別 AIPL プログラム（編集して再ロードで即再プログラム可能）。

## 7 環境（最低5以上の要件を充足）
| id | 内容 | AIPL の見どころ |
|----|------|----------------|
| home_wave | ホーミング&ウェーブ | sin 波で全関節を連続駆動 |
| pick_place | A→B 搬送 | 9 フェーズ状態機械 + cnt で置き位置ずらし |
| stacking | 積み上げ | 同一位置へ反復配置→塔 |
| palletize | 3×3 格子 | col/row 整数カウンタから yaw/リーチを**計算** |
| sort_color | 色仕分け2ビン | side トグルで**条件分岐**、赤/青を左右へ |
| draw_circle | 円を描く | base yaw を等速回転、先端軌跡 |
| weld_seam | 溶接シーム往復 | pos/dir ピンポンで直線走査 |

## AIPL 契約（各 .abcl が守る規約）
- `class Motor { var a; method goto(x){a=x;} method get(){reply(a);} }`
- 関節は **グローバル var** `j0..j5, grip` で生成（→ ソフト/実機ともに名前でアドレス可能）。
- `class Controller`：`method bind(j0..j5,grip)` で参照保持、`method tick()` が各モータへ `send jN.goto(deg)`。
  `method reset()` で初期化。grip は 0=開..1=閉。

## Py-I の落とし穴（このプロジェクトで踏んだもの）
- `nil`/`null` リテラルは無い → アクター参照フィールドは `var x = 0;` で初期化。
- **`int` / `float` はパーサ予約語** でキャスト関数に使えない。`/` は常に**浮動小数除算**。
  → floor が要る所は整数カウンタを明示インクリメント（`int(t/seg)` を `sub++; if(sub>=seg){...}` に）。
  → int→float は `t * 0.06` の様に float リテラルとの演算で自然に昇格。
- `array_push(a,x)` は**破壊的更新で None を返す** → `a = array_push(...)` は禁止、`array_push(a,x);` のみ。
- 自己メソッド呼び出し（`now self.f()` / bare `f()`）は避ける → tick 内に全部インライン。
- ソフト Xinu の読み出しはモータの `get()`（mailbox FIFO）経由で goto 適用後を保証（field 直読みは1 step stale）。
- `/actor/send` の `arg` は宣言引数数に自動で切り詰め（0引数 get に arg=0 を渡しても OK）。

## 検証済み
- 7 環境すべて load→step、関節/grip が振り付け通りに遷移（API テスト）。
- ヘッドレス Chrome でレンダリング確認（FK 屈曲・パネル・グリッド）。スクショ /tmp/arm_ready.png。
- `POST /actor/load`（エディタ編集→再実行）/ `/actor/send` 手動 poke ともに動作。

## TODO / 次の一手
- 実機 Pi(Xinu) との結線テスト（`--xinu` 経路、aipl2c.exe ビルド要）。`xinu_send` 系の actor id 解決確認。
- 2リンク平面 IK を AIPL で実装（atan2/acos が無いので級数 or Newton）。現状は関節空間の振り付け。
- グリッパ近接判定の半径・支持面スナップの調整（積み上げのズレ）。
- 環境追加例: 障害物回避 / なぞり書き(文字) / 双腕協調。
