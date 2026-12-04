# lift2d-to-3d-keypoints

2D-3D点対応によるカメラパラメータ推定ツール + 推定結果を用いた 3DGS（gsplat）レンダリング検証

## 主な機能

**phase0: カメラパラメータ推定**

- 2D-3D点対応によるカメラ内部・外部パラメータ推定
- 歪み係数の推定（4係数 / 5係数 / 8係数広角対応、接線歪みゼロ固定）
- 内部パラメータ既知（K既知）での外部パラメータのみの推定
- 複数カメラの一括推定（K既知モード）
- 三角測量による外部パラメータ検証
- Ground Truthとの比較検証
- Calib_scene.toml / camera_params.csv 形式での結果出力

**phase4: gsplatレンダリング**

- 3DGS PLY + カメラポーズJSON のバッチレンダリング（連番PNG/MP4）
- 3DGSレンダリングへの人体キーポイント重ね描き（オクルージョン考慮、C3D入力）
- キャリブ推定結果のGT比較用静止画レンダリング（歪みモデル対応、`--distort`）
- Blenderからのカメラポーズ書き出し（通常カメラ / FPS頭部追従カメラ）
- C3D前処理（NPZ→C3D変換、時間方向平滑化）

## Setup

```bash
# phase0（プロジェクトルート）
uv sync

# phase4（独立した uv 環境）
uv sync --project phase4
```

## Run

phase0 のスクリプトは `phase0/` ディレクトリで実行する。

```bash
cd phase0

# 標準（4係数歪みモデル）
uv run python estimate_camera_params.py data/config.yaml

# 主点固定（cx, cyを画像中心に固定）
uv run python estimate_camera_params.py data/config.yaml --fix-center

# 主点固定 + k3（5係数）
uv run python estimate_camera_params.py data/config.yaml --fix-center --k3

# 広角レンズ（8係数歪みモデル）
uv run python estimate_camera_params.py data/config.yaml --wide

# 広角 + 主点固定
uv run python estimate_camera_params.py data/config.yaml --wide --fix-center

# 接線歪みゼロ固定（p1=p2=0、放射歪みのみ推定。--fix-center/--k3 と併用可、--wide とは併用不可）
uv run python estimate_camera_params.py data/config.yaml --fix-center --zero-tangent

# K既知モード（内部パラメータTOMLからR, tのみ推定）
uv run python estimate_camera_params.py data/config_lab2.yaml --intrinsic-toml data/ufukui/cam05520125_intrinsics.toml

# 複数カメラ一括推定（K既知モード、結果をTOMLファイルに出力）
uv run python estimate_camera_params.py data/config_lab2.yaml \
  --intrinsic-toml data/ufukui/intrinsics_all.toml \
  --output data/ufukui/extrinsic_all.toml

# 三角測量による外部パラメータ検証
uv run python verify_triangulation.py data/config_lab2.yaml data/ufukui/extrinsic_all.toml

# 推定結果の検証（Ground Truth比較）
uv run python phase0_verification.py data/config.yaml

# 2D座標を静止画上にプロットして可視化
# --camera: 対象カメラ名（config の target_camera が複数指定の場合は必須）
# --label:  基準点の番号（ObjectNameの数字部分）をラベル表示
uv run python visualize_points_2d.py data/config.yaml --label

# TOML→CSV変換（入力TOML・出力CSVの2引数が必須）
uv run python convert_toml_to_csv.py data/Calib_scene.toml data/camera_params.csv
```

### 推定モード

| オプション | 歪み係数 | 主点 |
|---|---|---|
| （なし） | k1, k2, p1, p2 | 推定 |
| `--fix-center` | k1, k2, p1, p2 | 画像中心に固定 |
| `--fix-center --k3` | k1, k2, p1, p2, k3 | 画像中心に固定 |
| `--wide` | k1, k2, p1, p2, k3, k4, k5, k6 | 推定 |
| `--wide --fix-center` | k1, k2, p1, p2, k3, k4, k5, k6 | 画像中心に固定 |
| `--zero-tangent` | k1, k2（p1, p2 は0固定。`--k3` 併用で k3 も推定、`--fix-center` 併用可、`--wide` とは併用不可） | オプションに従う |
| `--intrinsic-toml` | TOML読み込み（K既知、R,tのみ推定） | TOML読み込み |

### パラメータ範囲チェック（K未知モード）

推定完了後、再投影誤差の直後に `[パラメータ範囲チェック]` セクションが表示され、物理的に妥当な範囲を外れたパラメータに警告が出る（表示のみで終了コード・TOML/CSV 出力は不変。K既知モードは対象外）。

| 項目 | 正常範囲（S = max(画像幅, 画像高さ)） | 適用条件 |
|---|---|---|
| fx, fy | 0.3×S 〜 3.0×S | 常時 |
| fx/fy 比 | 0.9 〜 1.1 | 常時 |
| cx, cy | 画像中心 ± 10% | 主点推定時のみ（`--fix-center` なし） |
| \|k1\|, \|k2\|, \|k3\| | 1.0 以下 | 歪み推定時、`--wide` 以外（k3 は `--k3` 時のみ） |
| \|p1\|, \|p2\| | 0.01 以下 | 歪み推定時、`--zero-tangent` 以外（`--wide` でもチェック） |

警告が出た場合は点対応の誤り・点配置の偏り・パラメータ相殺（過学習）の可能性がある。`--zero-tangent` や `--fix-center` の使用を検討する。

### レンズと推奨オプション

| レンズ | 画角 | 推奨オプション |
|---|---|---|
| 標準レンズ | ~60° | （オプションなし） |
| 広角レンズ | 60-100° | `--wide` |
| 魚眼レンズ | >120° | 別途fisheyeモデルが必要 |

## 3D基準点CSVの生成

Blender上で `phase0/blender/mk_points_3d.py` を実行する。Blenderファイル内の「基準点」コレクションから `基準_NNN` にマッチするオブジェクトの座標を抽出し、`kijunten_locations.csv` をBlenderファイルと同じディレクトリに出力する。

## データフォーマット

### ファイル構成

```
phase0/data/
├── config_*.yaml          # 設定ファイル（カメラ別）
├── kijunten_locations*.csv # 3D座標（全カメラ共通）
├── points_2d*.csv          # 2D座標（全カメラ、縦持ち）
├── camera_params.csv       # カメラパラメータ（検証用）
└── ufukui/                 # 内部パラメータTOML（K既知モード用）
    └── *_intrinsics.toml
```

### kijunten_locations.csv

```csv
ObjectName,X,Y,Z
基準_01,-0.0199,-0.2968,-0.1913
基準_02,...
```

### points_2d.csv（行の順番自由）

```csv
ObjectName,camera_name,X,Y
基準_01,cam01,780,913
基準_02,cam01,1877,483
基準_01,cam02,523,845
...
```

### config.yaml

```yaml
target_camera: cam01
camera_params: camera_params.csv
points_3d: kijunten_locations.csv
points_2d: points_2d.csv
image_width: 960
image_height: 540
```

- `camera_params` は検証スクリプト（`phase0_verification.py`）のみ使用
- `image_width`, `image_height` のデフォルトは 960x540
- K既知モード（`--intrinsic-toml`）使用時は画像サイズをTOMLから取得

### 内部パラメータTOML（Calib_scene.toml形式）

```toml
[cam05520125]
name = "cam05520125"
size = [1920.0, 1080.0]
matrix = [[1177.3399, 0.0, 956.7042], [0.0, 1177.8163, 495.7718], [0.0, 0.0, 1.0]]
distortions = [-0.0536, 0.0983, -0.0054, -0.0027]
rotation = [0.0, 0.0, 0.0]
translation = [0.0, 0.0, 0.0]
fisheye = false
```

- `fisheye = true` のセクションは未対応（エラー終了する。魚眼モデルは別途対応が必要）
- `--output` に `--intrinsic-toml` と同じパスは指定できない（入力TOMLの上書き防止のためエラー終了する）

## phase4: gsplatレンダリング

phase0 とは独立した uv 環境（`phase4/pyproject.toml`）。スクリプトは `phase4/` ディレクトリで実行する。

### 実行環境の注意

- **CUDA GPU 必須**（render.py / render_keypoints.py / render_fps_video.py）。gsplat の CUDA 拡張が初回実行時に JIT コンパイルされるため、環境変数 **`TORCH_CUDA_ARCH_LIST="9.0+PTX"` を必ず付ける**（理由の詳細は CLAUDE.md 参照）
- `render_fps_video.py` の MP4 モードは **ffmpeg / ffprobe（libx264 エンコーダが有効なビルド）も必須**（開始前に検査され、なければエラー終了）
- `camera_pose.py` / `fps_camera_pose.py` は Blender 内スクリプト（`blender -b ... --python ...` で実行。fps_camera_pose.py は Blender 4.5.5）
- `npz_to_c3d.py` / `c3d_to_npz.py` / `filter_c3d.py` / `filter_npz.py` は Blender・GPU 不要（render_fps_video.py の `--dump-poses` モードも GPU 不要）
- データファイル（PLY・ポーズJSON・C3D・.blend）は `phase4/data/` に置く（git管理外）

### スクリプト一覧

| スクリプト | 役割 |
|---|---|
| `camera_pose.py` | Blenderカメラのポーズ（c2w）をJSONに書き出し |
| `fps_camera_pose.py` | FPS頭部追従カメラのポーズ書き出し（ヘッドレスでも向きを計算） |
| `npz_to_c3d.py` | リフトアップ済み3DキーポイントNPZ → C3D 変換（Blender取り込み対応） |
| `c3d_to_npz.py` | C3D（1人分）→ NPZ 変換（`render_fps_video.py` の入力用） |
| `filter_c3d.py` | C3Dキーポイントの時間方向平滑化（Butterworth 2次 filtfilt・ゼロ位相） |
| `filter_npz.py` | NPZキーポイントの時間方向平滑化（NPZ→NPZ、C3D・Blender不要） |
| `render.py` | PLY + ポーズJSON のバッチレンダリング（連番PNG/MP4） |
| `render_keypoints.py` | キャリブTOMLカメラでの3DGSレンダリング + キーポイント重ね描き（複数人対応） / 静止画モード |
| `refine_extrinsics.py` | 手動点（一意6点以上）+ LoFTR 自動マッチングによる外部パラメータ精緻化（K既知）。`--config` で設定YAML指定可 |
| `adjust_extrinsics_multiview.py` | 8台多視点同時外部パラメータ調整（MASt3Rクロス対応点 + 3DGSアンカーのバンドル調整、K既知）。`--config` で設定YAML指定可 |
| `estimate_wizard_step1.py` | 推定ウィザードの前半（対話式 CLI）。原本を検査し、作業フォルダ `phase4/data/EIL/{名前}/` とカメラ名を決め、2D 点を打てる範囲の画像を書き出して終わる（feat-045 / feat-046） |
| `estimate_wizard_step2.py` | 推定ウィザードの後半（対話式 CLI）。作業フォルダ名を答え、2D・3D 基準点の名前照合と確認画像での確認、入力のコピー、共用設定YAMLの作成をしてから、書き出し → 前処理 → 推定を実行する（feat-045 / feat-046） |
| `extract_photo_info.py` | 原本画像の Exif から 35mm 換算焦点距離を読み、写真情報ファイル（`prepare_phone_photo.py` の入力）に書き出す。上書きしない。`--config` で設定YAML指定可（前処理・推定と 1 つの YAML を共用できる。feat-044） |
| `prepare_phone_photo.py` | スマートフォン静止画の前処理（Exif 検査、16:9 中央切り抜き → 1920x1080、写真情報ファイルから初期 TOML、2D 点の座標変換。feat-041）。`--config` で設定YAML指定可（`estimate_intrinsics_loop.py` と 1 つの YAML を共用できる。feat-043） |
| `estimate_intrinsics_loop.py` | レンダ＋マッチング反復による内部パラメータ（f・主点・k1・k2）と外部パラメータの同時推定 → `refine_extrinsics.py` で最終精緻化 → 重ね合わせ評価（スマートフォン静止画用。feat-041）。`--config` で設定YAML指定可（`prepare_phone_photo.py` と共用可。feat-043） |
| `evaluate_overlay.py` | 写真とレンダの重ね合わせ評価（DIS オプティカルフローのずれの統計・合否判定・確認画像。feat-041） |
| `render_fps_video.py` | NPZ直読みの一人称視点（FPS）動画一括生成（Blender・C3D 不要、再開可能、YAML設定対応、`--gpus` でチャンク並列レンダリング、`--start-frame` / `--end-frame` でフレーム範囲指定） |

### camera_pose.py（カメラポーズ書き出し）

```bash
blender -b data/FPS-camera.blend --python camera_pose.py -- --camera FPSCamera
```

| オプション | 既定値 | 説明 |
|---|---|---|
| `--camera` | （必須） | カメラオブジェクト名 |
| `--output` | `data/<カメラ名>_poses.json` | 出力JSONパス |

### fps_camera_pose.py（FPS頭部追従カメラのポーズ書き出し）

アーマチュア＋アンカー＋子カメラ構成の .blend 用。`frame_change_post` ハンドラが `-b`（ヘッドレス）で発火しない問題に対応するため、Frankfurt平面ベースの姿勢計算を内蔵している。

```bash
/home/sakagawa/Downloads/apps/blender-4.5.5-linux-x64/blender -b data/Blender/session001_world_22pt.blend \
    --python fps_camera_pose.py -- --camera Cam_FPS --output data/Cam_FPS_poses.json
```

| オプション | 既定値 | 説明 |
|---|---|---|
| `--camera` | （必須） | カメラオブジェクト名 |
| `--armature` | `E00000` | アーマチュア名 |
| `--anchor` | `Cam_Anchor` | アンカーEmpty名 |
| `--output` | `data/<カメラ名>_poses.json` | 出力JSONパス |

### npz_to_c3d.py（NPZ→C3D変換）

world座標系 (X,Y,Z)[m] の NPZ を、Blender io_anim_c3d で正立取り込みできる C3D（mm / +Z / +Y 規約）に変換する。

```bash
uv run python npz_to_c3d.py data/session001_world_22pt.npz
```

| オプション | 既定値 | 説明 |
|---|---|---|
| `--output` | `<入力>.c3d` | 出力C3Dパス |
| `--fps` | `30.0` | フレームレート（C3D point rate） |

### c3d_to_npz.py（C3D→NPZ変換。feat-039）

C3D（1ファイル=1人分。Pose2Sim 出力・`npz_to_c3d.py` 出力のどちらも可）を、`render_fps_video.py` の入力 NPZ（`npz_to_c3d.py` 入力と同一フォーマット: `x3d_world` world座標[m]・`frame_ids`・`joint_names`）に変換する。

- 座標変換は `render_keypoints.py` と同一（C3D raw `(px, py, pz)`[mm] → `(pz, px, py) × 0.001`[m]）。C3D の全マーカー・全フレームを書き出す
- `frame_ids` は C3D のフレーム番号をそのまま使う（Pose2Sim 出力は 1 始まり。ファイル名の 0 始まりの番号とは 1 ずれる）
- 欠損点（residual が 0 以上でない・座標に NaN・座標が厳密に (0,0,0)）は NaN にする。頭部7点が無い C3D は警告のみで変換する
- 一時ファイルに書き出して読み戻し検証後に確定する（失敗時に不完全な NPZ を残さない）。途中で切れた C3D・マーカー名の重複などはエラー（終了コード1）

```bash
uv run python c3d_to_npz.py data/person1.c3d                              # → data/person1.npz
uv run python c3d_to_npz.py data/person1.c3d --output data/person1_world.npz
```

| オプション | 既定値 | 説明 |
|---|---|---|
| `--output` | `<入力>.npz` | 出力NPZパス（拡張子 `.npz` 必須。既存ファイルは上書き） |

### filter_c3d.py（C3D時間方向平滑化）

リフトアップ推定由来のジッターを Butterworth 2次 filtfilt（ゼロ位相）で除去する。入力は本プロジェクト規約のC3D（`npz_to_c3d.py` 出力）限定。

```bash
uv run python filter_c3d.py data/session001_world_22pt.c3d
```

| オプション | 既定値 | 説明 |
|---|---|---|
| `--output` | `<入力>_filtered.c3d` | 出力C3Dパス |
| `--cutoff` | `6.0` | カットオフ周波数[Hz]。下げるほど滑らか |
| `--rate` | なし | サンプリング周波数の補完（C3Dのpoint rate欠損時のみ使用可） |
| `--max-gap` | `10` | 線形補間する欠損ギャップ長の上限[フレーム]。超過はセグメント分割 |

### filter_npz.py（NPZ時間方向平滑化）

リフトアップ済み3DキーポイントNPZ（`npz_to_c3d.py` 入力と同一フォーマット）を C3D 変換なしで直接平滑化し、新しいNPZに書き出す。フィルタは `filter_c3d.py` と同一（Butterworth 2次 filtfilt・ゼロ位相）。NaN（人不在区間）は出力でも NaN のまま維持し、必須3キー以外の追加キーは無加工でコピーする。

```bash
uv run python filter_npz.py data/session001_world_22pt.npz --fps 30
```

| オプション | 既定値 | 説明 |
|---|---|---|
| `--fps` | （必須） | サンプリング周波数[Hz]（NPZに記録がないため必須） |
| `--output` | `<入力>_filtered.npz` | 出力NPZパス |
| `--cutoff` | `6.0` | カットオフ周波数[Hz]。下げるほど滑らか |
| `--max-gap` | `10` | 線形補間する欠損ギャップ長の上限[フレーム]。超過はセグメント分割 |

### render.py（バッチレンダリング）

```bash
# dry-run（画像保存なしで動作確認・速度計測）
TORCH_CUDA_ARCH_LIST="9.0+PTX" uv run python render.py data/project.ply data/FPSCamera_poses.json --dry-run

# 連番PNG + MP4
TORCH_CUDA_ARCH_LIST="9.0+PTX" uv run python render.py data/project.ply data/FPSCamera_poses.json --mp4
```

| オプション | 既定値 | 説明 |
|---|---|---|
| `--output-dir` | `./data/images` | 出力ディレクトリ |
| `--background` | `0 0 0` | 背景色 RGB（0-1、3値） |
| `--rotate-z90` | OFF | ワールドZ軸まわりに90°回転して描画 |
| `--start-frame` / `--end-frame` | なし | フレーム範囲（両端含む） |
| `--dry-run` | OFF | 画像を保存せず速度計測のみ |
| `--mp4` | OFF | MP4も出力 |
| `--mp4-fps` | `30` | MP4フレームレート（整数） |

### render_keypoints.py（キーポイント重ね描き / 静止画モード）

2つのモードがある。

**動画モード**（`keypoints_path` を渡す）: キャリブTOMLのカメラで3DGSをレンダリングし、人体キーポイント（Halpe26 + Spine/Thorax の既知28マーカー、欠損許容）をオクルージョン考慮で全フレーム重ね描きする。欠損として描画スキップする点は、C3D の residual < 0・NaN・座標が厳密に (0,0,0) の点（(0,0,0) は Pose2Sim 出力C3Dの欠損表現。bug-005）。キーポイント入力は **C3D と NPZ の両対応**（feat-032。拡張子 `.npz`〔大小無視〕で NPZ と判別、それ以外は C3D）。NPZ は `npz_to_c3d.py` 入力と同一フォーマット（`x3d_world` world座標[m]）を直接読むため事前変換は不要。NPZ の `pnp_ok` は参照せず全フレーム描画する（NaN の関節のみ描画スキップ）。出力は連番PNG（`frame_<フレーム番号:06d>.png`。フレーム番号は C3D では frame_no、NPZ では絶対 `frame_ids`）と `--mp4` 指定時のMP4。

`--fps-frustum` を付けると、頭部7点（LEye/REye/LEar/REar/Nose/Head/Neck）から計算した FPSカメラ（一人称視点。`render_fps_video.py` と同一の数式、視点=両目中点）の**視錐台ワイヤフレーム**（マゼンタ、稜線4本+遠端矩形4辺）をオクルージョン考慮で重ね描きする（feat-034）。FOV は `--fps-camera` で指定した TOML カメラの K・解像度から決まり、`--fps-toml` で別TOMLファイルを指定できる（省略時は `toml_path` から検索）。奥行きは `--frustum-depth`（既定 0.5m）の固定打ち切り長。頭部7点がマーカー構成に無い入力はエラー、フレーム単位の欠損・縮退はそのフレームのみ視錐台を描かず継続する（終了時に描画フレーム数のサマリを表示）。

**複数人**（feat-037）: 位置引数 `keypoints_path` に **1人1ファイル**で C3D を複数並べると、同じ3DGS背景に全員のスケルトンを重ね描きする（指定順に P1, P2, …。位置引数はオプションより前に連続して書く）。複数人の指定は **C3D のみ**（NPZ が混ざると終了コード2。NPZ は1人のときのみ）で、全ファイルの point rate が一致しない場合は終了コード1。出力フレームは全員のフレーム番号の和集合（`--start-frame` / `--end-frame` はこの和集合に適用）で、そのフレームにデータが無い人物は描かない。人物同士の前後は、有効点のカメラ深度の平均が大きい（奥の）人物から描く（関節単位の人物間隠蔽はしない。3DGS とのオクルージョンは人物ごとに従来どおり）。複数人のときは各人物の頭部（Head、無ければ画像上で最も上の有効点）の上に白文字・黒縁の `P<番号>` ラベルを常に描く（基準点が画面外ならラベルも画面外で切り取られる）。1ファイルのときは従来と出力が同一でラベルは描かない。`--fps-frustum` の視錐台は `--fps-person`（既定 1）で指定した1人を描く。`--fps-person all` で全人物の視錐台を同時に描く（feat-038。全員マゼンタ、FOV・奥行きは全員共通、頭部マーカーが無い人物が1人でもいれば終了コード1。1ファイルのときの `all` は `1` と同じ）。

```bash
# C3D 入力
TORCH_CUDA_ARCH_LIST="9.0+PTX" uv run python render_keypoints.py \
    data/Blender/point_cloud.ply data/Blender/Config_scene.toml data/Blender/keypoints.c3d \
    --camera cam41520554 --near-plane 0.5 --output-dir /tmp/keypoints --mp4

# 複数人（feat-037。1人1 C3D、指定順に P1, P2）
TORCH_CUDA_ARCH_LIST="9.0+PTX" uv run python render_keypoints.py \
    data/Blender/point_cloud.ply data/Blender/Config_scene.toml data/patient.c3d data/staff.c3d \
    --camera cam41520554 --near-plane 0.5 --output-dir /tmp/keypoints --mp4

# NPZ 入力（拡張子を .npz にするだけ。それ以外のオプションは同一）
TORCH_CUDA_ARCH_LIST="9.0+PTX" uv run python render_keypoints.py \
    data/Blender/point_cloud.ply data/Blender/Config_scene.toml data/keypoints.npz \
    --camera cam41520554 --near-plane 0.5 --output-dir /tmp/keypoints --mp4

# FPSカメラ視錐台ワイヤフレームつき（feat-034。FPSカメラは別TOMLから取得する例）
TORCH_CUDA_ARCH_LIST="9.0+PTX" uv run python render_keypoints.py \
    data/Blender/point_cloud.ply data/Blender/Config_scene.toml data/keypoints.npz \
    --camera cam41520554 --fps-frustum \
    --fps-toml data/Calib_FPSCamera.toml --fps-camera FPSCamera \
    --near-plane 0.5 --output-dir /tmp/keypoints --mp4
```

**静止画モード**（`--no-keypoints`。`keypoints_path` は省略必須）: 3DGS背景のみの `still_<カメラ名>.png` を1枚出力する（再実行時は上書き）。`--distort` を付けるとTOMLの歪み係数（長さ4/5/8対応）で歪みモデルレンダリングになり、`estimate_camera_params.py` の推定結果をGT実写と視覚比較する用途に使う。

```bash
# ピンホール静止画
TORCH_CUDA_ARCH_LIST="9.0+PTX" uv run python render_keypoints.py \
    data/Blender/point_cloud.ply data/Blender/Config_scene.toml \
    --camera cam41520554 --near-plane 0.5 --no-keypoints --output-dir /tmp/calib_check

# 歪みモデル静止画（GT比較用）
TORCH_CUDA_ARCH_LIST="9.0+PTX" uv run python render_keypoints.py \
    data/Blender/point_cloud.ply data/Blender/Config_scene.toml \
    --camera cam41520554 --near-plane 0.5 --no-keypoints --distort --output-dir /tmp/calib_check
```

| オプション | 既定値 | 説明 | 使えるモード |
|---|---|---|---|
| `--camera` | （必須） | TOML内の対象カメラ名 | 両方 |
| `--near-plane` | `0.1` | nearクリップ距離[m]。`0.01` だとカメラ至近のfloaterで黒い靄になるため `0.5` 推奨 | 両方 |
| `--output-dir` | `./data/keypoints_<カメラ名>` | 出力ディレクトリ | 両方 |
| `--background` | `0 0 0` | 背景色 RGB（0-1、3値） | 両方 |
| `--no-keypoints` | OFF | 静止画モード（`keypoints_path` 省略必須） | — |
| `--distort` | OFF | TOMLの歪み係数で歪みレンダリング（gsplat 3DGUT経路） | 静止画のみ |
| `--no-occlusion` | OFF | 深度によるキーポイント隠蔽を無効化（比較用） | 動画のみ |
| `--occlusion-margin` | `0.05` | オクルージョン判定の深度マージン[m] | 動画のみ |
| `--start-frame` / `--end-frame` | なし | フレーム番号の範囲（両端含む。C3D は frame_no、NPZ は絶対 `frame_ids`）。1フレームだけ出すなら両方に同じ値 | 動画のみ |
| `--mp4` | OFF | MP4も出力（fps既定はC3D rate、NPZはレート情報が無いため30） | 動画のみ |
| `--mp4-fps` | C3D rate（NPZは30） | MP4フレームレート（小数可） | 動画のみ |
| `--no-png` | OFF | 連番PNG保存をスキップしMP4のみ出力（`--mp4` 併用必須。数万フレームで大幅高速化） | 動画のみ |
| `--fps-frustum` | OFF | FPSカメラ（頭部キーポイント由来）の視錐台ワイヤフレームをマゼンタで重ね描き（`--fps-camera` 必須） | 動画のみ |
| `--fps-camera` | なし | 視錐台のFOVに使うTOML内カメラ名（`--fps-frustum` 専用） | 動画のみ |
| `--fps-toml` | `toml_path` と同じ | `--fps-camera` を検索するTOMLファイル（`--fps-frustum` 専用） | 動画のみ |
| `--frustum-depth` | `0.5` | 視錐台の奥行き[m]（`--fps-frustum` 専用。有限かつ0より大きい値のみ） | 動画のみ |
| `--fps-person` | `1` | 視錐台を描く人物番号（1始まり、キーポイントファイルの指定順。1〜人数の整数、または `all` で全人物〔小文字のみ。feat-038〕。`--fps-frustum` 専用） | 動画のみ |
| `--config` | なし | 設定YAML（フラット `key: value`。feat-029 と同方式）。優先順位は CLI 明示指定 > 設定YAML > 既定値 | 両方 |

静止画モードで動画専用オプションを指定するとエラー（終了コード2）になる。

**設定YAML（`--config`。feat-033）**: 位置引数を含む全オプションを YAML に書ける（設定キーは CLI オプション名のハイフンをアンダースコアに置換した名前。位置引数は `ply_path` / `toml_path` / `keypoints_path`）。必須項目（`ply_path` / `toml_path` / `camera`）は CLI か YAML のどちらかで指定すればよい。フラグ系（`no_occlusion` / `mp4` / `no_png` / `no_keypoints` / `distort` / `fps_frustum`）は `true` / `false`（小文字のみ）で書き、CLI からは true 方向のみ上書き可（YAML の `true` を false に戻すには YAML を編集する）。`background` はスペース区切り3値。`keypoints_path` は複数人のとき `;`（半角セミコロン）区切りで1行に並べる（例: `keypoints_path: a.c3d; b.c3d`。前後の空白は無視、`;` を含まない値は空白入りパスも含め従来どおり1個のパス。末尾 `;`・`;;`・空値は終了コード2。CLI で位置引数のキーポイントを渡すと YAML 側は丸ごと置き換え）。未知キー・型不正はキー名つきエラー（終了コード2）になる。

```yaml
# run_keypoints.yaml の例（プロジェクトルートから実行する場合のパス）
ply_path: /home/sakagawa/data/PLY/HandaiHospital-20251024-01/point_cloud/iteration_100/point_cloud.ply
toml_path: phase4/data/Blender/handai-hosp1_20251024.toml
keypoints_path: phase4/data/session001_f145749_world300_filtered.npz
camera: int_cam01_img
near_plane: 0.5
output_dir: phase4/data/keypoints_check
mp4: true
no_png: true
# FPS視錐台（feat-034。任意）
fps_frustum: true
fps_toml: phase4/data/Calib_FPSCamera.toml
fps_camera: FPSCamera
# 複数人（feat-037。任意）: keypoints_path を ; 区切りにし、視錐台の対象人物を指定
#keypoints_path: phase4/data/patient.c3d; phase4/data/staff.c3d
#fps_person: 2      # all で全人物の視錐台（feat-038）
```

```bash
# 設定YAMLのみで実行（一部だけCLIで上書きも可: 例 --mp4-fps 25）
TORCH_CUDA_ARCH_LIST="9.0+PTX" uv run --project phase4 python phase4/render_keypoints.py \
    --config phase4/data/run_keypoints.yaml
```

### refine_extrinsics.py（外部パラメータ精緻化。feat-026）

手動プロット点（カメラごとに一意な 2D-3D 対応 **6点以上**。多点 CSV はそのまま全点使用）を初期値に、3DGS レンダと LoFTR 自動マッチングの反復でカメラ外部パラメータ（R, t）を精緻化する。内部パラメータは入力 TOML の値を使う（K既知）。

```bash
# プロジェクトルートで実行（phase4 環境 + matcher_lab 環境を subprocess 連携）
TORCH_CUDA_ARCH_LIST="9.0+PTX" uv run --project phase4 python phase4/refine_extrinsics.py \
  --toml <入力TOML(Calib_scene形式)> --ply <3DGS PLY> --images-dir <実写画像ディレクトリ> \
  --points-3d <3D基準点CSV> --points-2d <2D点CSV> \
  --out-toml <出力TOML> --out-report <診断レポートtxt> \
  [--cameras cam1 cam2 ...] [--overwrite] [--init-pose-from-toml] [--seed-base 5000] [--tmp-dir <中間ファイル置き場>] [--config <設定YAML>]

# 設定YAMLで実行（feat-042。CLI 指定が YAML を上書き）
TORCH_CUDA_ARCH_LIST="9.0+PTX" uv run --project phase4 python phase4/refine_extrinsics.py --config <設定YAML> [--seed-base 6000 ...]
```

- 実写画像は `{images-dir}/{カメラ名}.png`（1920x1080 のみ対応）。対象カメラ省略時は 2D点 CSV に行がある全カメラを逐次処理
- 出力 TOML は入力の全カメラを保持し、受理カメラのみ rotation/translation を置換（入力ファイルは変更しない。既存出力の上書きは `--overwrite` 必須）
- 受理判定はサンプリング型（3チェーン×20サンプルの合意 f_c≥0.7。二峰時は手動点再投影で仲裁）。結果・失敗段・診断値はレポート参照
- `--init-pose-from-toml`（feat-047。設定キー `init_pose_from_toml`）: 手動点 PnP を行わず、入力 TOML の姿勢（rotation / translation）から精緻化を始める。前提条件（開始点と最終解の差 ≤ 50 cm / 10°）もこの姿勢と比べる。手動点は精度が低い前提で扱い、二峰の仲裁は自動マッチ点（各クラスタのサンプルの RMSE の中央値）で行う。最終解の手動点再投影中央値が 8.0 px を超えると、レポートに「手動点警告:」の行を出す（受理・不受理には使わない）。姿勢が要素数 3 でない、または nan・inf を含むカメラはそのカメラだけ失敗。指定しなければ従来どおり（手動点 PnP から開始）
- 事前準備: `uv sync --project matcher_lab` と LoFTR 重みのローカル配置（初回のみ `matcher_lab/loftr_smoke.py` の実行で自動取得）。実行時はオフラインで動作
- 処理時間の目安: 1カメラ 3〜6分（RTX 5060 Ti 実測）
- 設定YAML（`--config`。feat-042）: フラット `key: value` 形式（UTF-8。キーはオプション名の `--` を除き `-` を `_` にしたもの。未知のキー・型の誤りは終了コード 2）。優先順位は CLI > 設定YAML > 既定値で、必須項目は CLI か設定YAMLのどちらかにあればよい。相対パスは実行したカレントディレクトリが基準。`--config` は省略せずに書く（`--conf` などは終了コード 2。`--config` の追加により `--c` も曖昧になり使えない。`--ca` 以上は使える）。設定キーは `toml` `ply` `images_dir` `points_3d` `points_2d` `out_toml` `out_report`（以上必須）、`cameras`（スペース区切り）、`overwrite`・`init_pose_from_toml`（小文字 `true` / `false`。CLI からは true 方向にだけ上書き可）、`seed_base`、`tmp_dir`

設定YAMLの例:

```yaml
toml: phase4/data/10F/s25_20261124_152436_init.toml
ply: phase4/data/10F/point_cloud.ply
images_dir: phase4/data/10F/s25_images
points_3d: phase0/data/kijunten_locations_10F.csv
points_2d: phase4/data/10F/points_2d_s25_20261124_152436.csv
out_toml: phase4/data/10F/refined.toml
out_report: phase4/data/10F/refined_report.txt
cameras: s25_20261124_152436
# seed_base: 5000
# overwrite: true
```

### adjust_extrinsics_multiview.py（8台多視点同時外部パラメータ調整。feat-035）

feat-026 で個別に精緻化した8台の外部パラメータ（R, t）を、(1) 3DGSレンダ↔実写の LoFTR アンカー対応点と (2) カメラ間の実写同士の MASt3R クロス対応点（確定ポーズによるエピポーラ整合フィルタで対称偽マッチを除去）の再投影誤差を同時最小化するバンドル調整で一括調整する。K・歪みは入力 TOML の値を使う（K既知）。ホールドアウト評価つき診断レポートと、ポーズ確定カメラのみを含む Calib_scene 型 TOML を出力する。

```bash
# プロジェクトルートで実行（phase4 環境 + matcher_lab 環境を subprocess 連携）
TORCH_CUDA_ARCH_LIST="9.0+PTX" uv run --project phase4 python phase4/adjust_extrinsics_multiview.py \
  --toml <内部パラメータTOML(intrinsics_all型)> --ply <3DGS PLY> --images-dir <実写画像ディレクトリ> \
  --init-toml <初期ポーズTOML(feat-026出力等)> \
  --init-cameras cam1 cam2 ... \
  --out-toml <出力TOML> --out-report <診断レポートtxt> \
  [--cameras cam1 cam2 ...] [--overwrite] [--seed 5000] [--tmp-dir <中間ファイル置き場>] [--fresh-match] [--config <設定YAML>]

# 設定YAMLで実行（feat-042。CLI 指定が YAML を上書き）
TORCH_CUDA_ARCH_LIST="9.0+PTX" uv run --project phase4 python phase4/adjust_extrinsics_multiview.py --config <設定YAML> [--fresh-match ...]
```

- 実写画像は `{images-dir}/{カメラ名}.png`（1920x1080 のみ対応）。対象カメラ（`--cameras` 省略時は TOML×画像の積集合）は**全て `--init-cameras` で信頼指定されている必要がある**（外れがあればエラー終了。feat-026 出力 TOML は未精緻化カメラの無効ポーズを含み得るため明示指定必須）
- `--toml` からは K・歪み・画像サイズのみ使用（同 TOML の rotation/translation は読み捨て）。初期ポーズは `--init-toml` × `--init-cameras` から取る
- 処理段: ペアマッチング（NPZキャッシュ再利用、`--fresh-match` で再実行）→ エピポーラフィルタ（採用ペアグラフで全カメラ単一連結でなければエラー）→ アンカー取得 → バンドル調整（非悪化フォールバック: アンカー残差が 0.3px 超悪化したカメラは BA 前ポーズに戻す）→ ホールドアウト評価・レポート (a)〜(i)・TOML出力
- 事前準備: `uv sync --project matcher_lab` に加え、MASt3R のリポジトリ（`~/git/mast3r`）とチェックポイント（`~/data/models/mast3r/`）、LoFTR 重み（refine_extrinsics.py と共通）が必要
- 処理時間の目安: 初回はペアマッチ28ペア + アンカー8台の生成で数十分、中間NPZキャッシュ再利用時は10分前後（RTX 5060 Ti 実測。BA 本体は約4分）
- 設定YAML（`--config`。feat-042）: フラット `key: value` 形式（UTF-8。キーはオプション名の `--` を除き `-` を `_` にしたもの。未知のキー・型の誤りは終了コード 2）。優先順位は CLI > 設定YAML > 既定値で、必須項目は CLI か設定YAMLのどちらかにあればよい。相対パスは実行したカレントディレクトリが基準。`--config` は省略せずに書く（`--conf` などは終了コード 2。`--config` の追加により `--c` も曖昧になり使えない。`--ca` 以上は使える）。設定キーは `toml` `ply` `images_dir` `out_toml` `out_report`（以上必須）、`init_toml`（処理の開始に必要）、`init_cameras` `cameras`（スペース区切り）、`overwrite` `fresh_match`（小文字 `true` / `false`。CLI からは true 方向にだけ上書き可）、`seed`、`tmp_dir`

設定YAMLの例:

```yaml
toml: phase4/data/<部屋>/intrinsics_all.toml
ply: phase4/data/<部屋>/point_cloud.ply
images_dir: phase4/data/<部屋>/images
init_toml: phase4/data/<部屋>/refined.toml
init_cameras: cam01 cam02 cam03 cam04 cam05 cam06 cam07 cam08
out_toml: phase4/data/<部屋>/adjusted.toml
out_report: phase4/data/<部屋>/adjusted_report.txt
# fresh_match: true
```

### estimate_intrinsics_loop.py ほか（スマートフォン静止画の内部・外部パラメータ推定。feat-041）

3DGS を作った部屋で撮ったスマートフォンの静止画 1 枚（Galaxy S25 で確認）について、チェッカーボードを使わずに内部パラメータ（f（fx=fy）・主点・k1・k2）と外部パラメータ（R, t）を推定する。手順は 4 本のスクリプトで構成する（写真情報の書き出し → 前処理 → 推定。評価は推定の中で自動実行し、単体でも実行できる）。

**推定ウィザード（前半 `estimate_wizard_step1.py`・後半 `estimate_wizard_step2.py`。feat-045 / feat-046）**: 下の 3 ツールの準備と実行を対話でまとめて行う。設定YAMLを書いたり、ファイル名・ディレクトリ名を決めたりしなくてよい。2D 点を打つ作業に時間がかかるため、範囲画像の書き出しで終わる前半と、基準点の確認から推定までの後半に分かれている（点を打っている間はウィザードが動いていないので、ターミナルを閉じても通信が切れてもよい）。

```bash
# 前半（プロジェクトルートで実行）
uv run --project phase4 python phase4/estimate_wizard_step1.py
# → 範囲画像を見ながら 2D 点を打ち、2D 点 CSV を作る
# 後半（推定に GPU を使うため環境変数を付ける）
TORCH_CUDA_ARCH_LIST="9.0+PTX" uv run --project phase4 python phase4/estimate_wizard_step2.py
```

- 前半の対話:
  1. 原本のパスを答える。点を打つ前に、書き出し・前処理と同じ検査（16:9 に切り抜ける大きさ、Exif の向き・デジタルズーム、35mm 換算焦点距離の有無）を行い、不合格なら理由を表示して聞き直す。Exif の無い画像はウィザードでは扱えない（下の手順で写真情報ファイルを手で書いて手動実行する）
  2. 作業フォルダの名前（英数字・`_`・`-`。例 `20261126-01`）を答える。`phase4/data/EIL/{名前}/` に新しく作られる（既にある名前は聞き直し）
  3. カメラ名を答える（英数字・`_`・`-`。先頭の `-` と `metadata` は不可。既定は原本のファイル名）
  4. 範囲画像 `crop_area.png` と前半の記録 `wizard_step1.yaml` が書き出され、後半の起動コマンドと作業フォルダ名を表示して終わる。範囲画像で 2D 点を打てる範囲（4000x3000 なら x=1〜3998、y=376〜2623。範囲の外は暗い）を見ながら、GIMP などで原本に 2D 点を打ち、2D 点 CSV（UTF-8、`ObjectName,camera_name,X,Y`、`camera_name` はカメラ名、座標は原本の画素座標）を作る
- 後半の対話:
  1. 前半で作った作業フォルダの名前を答える（無い名前、前半が最後まで済んでいない作業フォルダは聞き直し）
  2. 2D 点 CSV と 3D 基準点 CSV のパスを答える。名前の照合（2D にだけある名前、重複、`,` `"` 改行を含む名前は誤り）と、範囲内の点が 6 点以上あるかを検査し、確認画像 `points_check.png`（範囲画像の上に点と番号）を見て y/n で答える。誤りや n のときは 2 つのパスを聞き直す
  3. 3DGS の PLY ファイルのパスを答える。入力が作業フォルダにコピーされ、共用設定YAML `job.yaml` が書かれる
  4. 「実行しますか」に y で、書き出し → 前処理 → 推定 が順に実行される（n なら手で実行するコマンドを表示して終了）
- 作業フォルダの構成（名前はウィザードが決め、入力と出力はすべて `job.yaml` に絶対パスで書く）: `original.jpg`（原本のコピー。拡張子は原本のまま）、`crop_area.png`、`wizard_step1.yaml`（前半の記録）、`points_check.png`、`points_2d_original.csv`、`points_3d.csv`、`point_cloud.ply`（PLY のコピー。約 100MB）、`job.yaml`、`.wizard_step2.lock`（後半の同時実行を防ぐ）、`photo_info.yaml`（書き出し）、`images/`・`init.toml`・`points_2d.csv`（前処理）、`out/`（推定）
- 中断したときの続け方:
  - 前半の途中: 新しい作業フォルダ名で前半をやり直す（前半の記録が無い作業フォルダは後半で使えない）
  - 後半の、`job.yaml` を書く前: 同じ作業フォルダ名で後半をもう一度実行すると、基準点の確認から続けられる
  - `job.yaml` を書いた後: その作業フォルダで後半を起動すると、入力済みである旨と手で実行する 3 コマンドを表示して終わる（終了コード 1）
  - 3 ツールの実行中: ウィザードが失敗・Ctrl+C を受けたときは、続きを手で実行するコマンドを表示する（前処理には `--overwrite`、推定には新しい出力先 `out_2` などを `--out-dir` で付ける）。通信の切断などでウィザードごと終わった場合の自動判定はしないので、各ツールのエラーメッセージに従って続ける。実行中の切断が心配な場合は、後半を tmux などの中で実行する
- 同じ作業フォルダで後半を 2 つ同時に起動すると、後から起動したほうは「別のプロセスで実行中」と表示して終わる
- 終了コード: 前半 0=成功、1=ファイル操作の失敗・中断、2=引数エラー。後半 0=成功（または実行しないを選んだ）、1=ツールの失敗・ファイル操作の失敗・中断・入力済み・実行中、2=引数エラー
- 前提: `phase4/data` と `phase4/data/EIL` は通常のディレクトリ（シンボリックリンクは対象外）。`estimate_wizard.py` は前半・後半が共通に使う関数の置き場で、単独では起動しない

```bash
# 0. 写真情報の書き出し（原本の Exif の 35mm 換算焦点距離を写真情報ファイルに書く。feat-044。
#    Exif の無い画像では実行せず、写真情報ファイルを手で書く）
uv run --project phase4 python phase4/extract_photo_info.py \
  --image <原本JPEG> --photo-info <写真情報ファイル（存在しない新しいパス）> [--config <設定YAML>]

# 1. 前処理（Exif 検査、16:9 中央切り抜き → 1920x1080、写真情報ファイルの 35mm 換算焦点距離から初期 TOML、2D 点の座標変換）
uv run --project phase4 python phase4/prepare_phone_photo.py \
  --image <原本JPEG> --photo-info <写真情報ファイル> --camera <カメラ名> \
  --images-dir <前処理後画像の出力ディレクトリ> --init-toml <初期TOML> \
  --points-2d-original <原本座標の2D点CSV> --points-2d <前処理後座標の2D点CSV> \
  [--overwrite] [--config <設定YAML>]

# 2. 推定（手動点 PnP → 反復（i=0 は MASt3R、i≥1 は LoFTR）で内部・外部パラメータを同時最小二乗
#    → 収束後に refine_extrinsics.py で外部パラメータを最終精緻化 → 重ね合わせ評価まで自動）
TORCH_CUDA_ARCH_LIST="9.0+PTX" uv run --project phase4 python phase4/estimate_intrinsics_loop.py \
  --init-toml <初期TOML> --camera <カメラ名> --ply <3DGS PLY> --images-dir <前処理後画像ディレクトリ> \
  --points-3d <3D基準点CSV> --points-2d <前処理後座標の2D点CSV> --out-dir <新規の出力ディレクトリ> \
  [--tmp-dir <新規の中間ファイル置き場>] [--config <設定YAML>]

# 0'+1'+2'. 1 つの共用設定YAMLを書き出し・前処理・推定に渡す（feat-043 / feat-044。CLI 指定が YAML を上書き）
uv run --project phase4 python phase4/extract_photo_info.py --config <共用設定YAML>
uv run --project phase4 python phase4/prepare_phone_photo.py --config <共用設定YAML>
TORCH_CUDA_ARCH_LIST="9.0+PTX" uv run --project phase4 python phase4/estimate_intrinsics_loop.py --config <共用設定YAML>

# 3. 重ね合わせ評価だけを単体で行う場合
TORCH_CUDA_ARCH_LIST="9.0+PTX" uv run --project phase4 python phase4/evaluate_overlay.py \
  --toml <TOML> --camera <カメラ名> --ply <3DGS PLY> --image <前処理後画像PNG> \
  --out-prefix <出力接頭辞> [--overwrite]
```

- 書き出し・前処理・推定は、同じファイル・同じ値に同じ名前を使う（CLI と設定キーの違いは `--` の有無と `-` / `_` だけ）。書き出しが書く `--photo-info` を前処理が同じ名前で読み、前処理が書く `--images-dir`・`--init-toml`・`--points-2d` を、推定が同じ名前で読む
- 写真情報ファイル（feat-044）: フラットな `key: value` 形式（UTF-8）で、項目は `focal_length_35mm`（35mm 換算焦点距離〔mm〕。0 より大きい有限の数値、小数可）の 1 つだけ。`#` で始まる行はコメント。未知のキーがあると前処理が終了コード 1。`focal_length_35mm` は、スマートフォンのセンサー全体（4:3）を基準にした 35mm 換算焦点距離（Exif に記録される値）。16:9 で撮った写真でも 4:3 のときと同じ値を書く（前処理が縦横比を考慮して画素単位の焦点距離に直す。bug-008）。例:

  ```yaml
  # 写真情報ファイル（extract_photo_info.py が Exif から書き出し。feat-044）
  focal_length_35mm: 23
  ```

- Exif の無い画像（Exif を消して共有された画像など）では、書き出しは終了コード 1 になる（手で書くときの書式を表示する）。カメラの仕様などで 35mm 換算焦点距離を調べ、写真情報ファイルを手で書いて前処理に渡す。前処理は Exif の焦点距離を参照しない。向き（Orientation）とデジタルズーム（DigitalZoomRatio）の検査は Exif に値がある場合だけ行う
- 書き出しは上書きしない（`--overwrite` は無い）。`--photo-info` が既に存在すれば何も書かずに終了コード 1。書き出しの終了コード: 0=成功、1=入力エラー（画像を開けない・Exif に値が無い・出力済み・書き込み失敗）、2=引数エラー
- 再実行するとき: 写真情報ファイルが既にあれば書き出しを飛ばし、そのファイルをそのまま前処理に使う。作り直す場合は、そのファイルが写真情報ファイルであることを確かめてから手で削除する
- 前処理後の画像は 1920x1080 のみ対応（4:3 で撮った写真は上下を切り抜いて 16:9 にする）。ファイル名は `{images-dir}/{カメラ名}.png`（`refine_extrinsics.py` が読む既存の名前）。2D 点 CSV は原本の画素座標で用意し、前処理で変換する（画素中心規約）
- 前処理の `--camera` と推定の `--camera` は、パス区切り（`/`、`\`）や `..` を含まない名前に限る（違反は何も書かずに終了コード 1）
- 前処理の終了コード: 0=成功、1=入力エラー（写真情報ファイルの誤り、写真情報ファイルが前処理の出力と同じファイルを指す場合を含む）・Exif 検査不合格・出力済み（`--overwrite` で上書き可）、2=引数エラー
- `estimate_intrinsics_loop.py` の出力（`--out-dir` 配下）: `{カメラ名}_loop.toml`（ループ結果）、`{カメラ名}_final.toml`（最終結果）、`{カメラ名}_loop_report.txt`、`{カメラ名}_refine_report.txt`、評価の 4 ファイル（`{カメラ名}_eval.txt`、`_eval_blend.png`、`_eval_checker.png`、`_eval_flowmag.png`）
- 収束判定: 反復 i ≥ 1 で内部パラメータの変化量 Δ_intr < 2.0px（上限 8 反復）。未収束の場合も最後の反復の値で `{カメラ名}_loop.toml` を書いて終了コード 3
- ループの開始姿勢（bug-009）: 全手動点の PnP で求める（SQPnP で初期値を求めて反復で詰める。外れ値は除かないので、初期 TOML の焦点距離が数 % ずれていても失敗しない）。名前の付け間違いは開始姿勢を崩すので、確認画像で確かめる
- 最終精緻化（feat-047）: `refine_extrinsics.py` に `--init-pose-from-toml` を付けて呼び、ループの結果の姿勢から精緻化を始める（前提条件の比較相手も同じ姿勢）。手動の基準点がずれていても、それだけでは不受理にならない。最終解と手動点が食い違う（手動点再投影中央値 > 8.0 px）と「手動点警告:」の行を画面とループのレポートに出す（受理・不受理には使わない）。警告が出たら 3D 基準点 CSV・2D 点 CSV を確認する
- 推定の終了コード: 0=成功（評価まで実行。評価の合否は問わない）、1=入力エラー・環境異常・出力済み、2=引数エラー、3=ループ失敗・未収束・範囲外、4=最終精緻化で不受理
- 推定に `--overwrite` は無い。`--out-dir` と、指定した場合の `--tmp-dir` は**存在しない新しいパス**を指定する（処理開始前に新しく作る。既に存在すれば空でも終了コード 1）。再実行は新しいパスを指定するか、前回のディレクトリを手で削除する。前処理の出力と写真情報ファイル（`--photo-info`）を `--out-dir`・`--tmp-dir` の配下に置かない（書き出し・前処理がディレクトリを作るため推定が終了コード 1 になる）。同じ出力先での同時実行はしない（bug-006 で、途中で書く一時ファイル・中間ファイルが入力を上書きしないよう修正）
- 評価の合否: 集計対象画素の割合 ≥ 0.10 かつ写真→レンダのずれ（DIS）の中央値 ≤ 1.0px で「合格」。p95 は記録のみ（3DGS の局所的な再現誤差に左右されるため）。`_eval.txt` には丸めない値 `valid_ratio_raw`・`median_raw` も出る
- 事前準備: `uv sync --project matcher_lab`、MASt3R（`~/git/mast3r`、`~/data/models/mast3r/`）と LoFTR 重み（`refine_extrinsics.py` と共通）
- 処理時間の目安: 前処理は数秒、推定は約 2.5 分（10F の実データ、RTX 5060 Ti。うち `refine_extrinsics.py` が約 2 分）
- 設定YAML（`--config`。書き出しは feat-044、前処理は feat-043、推定は feat-042）: `extract_photo_info.py`・`prepare_phone_photo.py`・`estimate_intrinsics_loop.py` が対応（`evaluate_overlay.py` は非対応）。フラット `key: value` 形式（UTF-8。キーはオプション名の `--` を除き `-` を `_` にしたもの）。優先順位は CLI > 設定YAML > 既定値で、必須項目は CLI か設定YAMLのどちらかにあればよい。相対パスは実行したカレントディレクトリが基準。**1 つの設定YAMLを 3 ツールに渡せる**: 他のツールのキーは黙って無視し（値の検査もしない）、どのツールにも無いキーと型の誤りは終了コード 2
  - 書き出しのキー: `image` `photo_info`（以上必須）。`photo_info` は存在しない新しいパスを書く
  - 前処理のキー: `image` `photo_info` `camera` `images_dir` `init_toml` `points_2d_original` `points_2d`（以上必須）、`overwrite`（小文字 `true` / `false`。CLI からは true 方向にだけ上書き可。前処理だけのキーで、書き出しには効かない）
  - 推定のキー: `init_toml` `camera` `ply` `images_dir` `points_3d` `points_2d` `out_dir`（以上必須）、`tmp_dir`。`out_dir`・`tmp_dir` は CLI と同じく存在しない新しいパスを書く。推定は `image` `photo_info` `points_2d_original` `overwrite` を無視する
  - 3 ツールともオプションの省略形を受け付けない（`--conf`、`--init` なども終了コード 2）。相手のツールのオプション（例: 推定に `--image`）を CLI で渡すと終了コード 2
- 削除したオプション（feat-044）: 前処理の `--expect-model`・`--expect-focal-mm`（キー `expect_model`・`expect_focal_mm`）。設定YAMLに残っていると 3 ツールとも終了コード 2
- 名前の変更（feat-043。旧名は使えない）: 前処理 `--out-toml` → `--init-toml`、`--points-2d-out` → `--points-2d`、`--points-2d-in` → `--points-2d-original`。推定 `--toml`（キー `toml`）→ `--init-toml`（キー `init_toml`）

共用設定YAMLの例（書き出し・前処理・推定に `--config` で渡す。プロジェクトルートで実行）:

```yaml
camera: s25_20261124_152436
# 書き出しと前処理が読む
image: phase4/data/10F/s25_original/20261124_152436.jpg
# 書き出しが書き、前処理が読む
photo_info: phase4/data/10F/job_s25_photo_info.yaml
# 前処理が読む
points_2d_original: phase0/data/points_2d_10F.csv
# 前処理が書き、推定が読む
images_dir: phase4/data/10F/job_s25_images
init_toml: phase4/data/10F/job_s25_init.toml
points_2d: phase4/data/10F/job_s25_points_2d.csv
# 推定が読む・書く
points_3d: phase0/data/kijunten_locations_10F.csv
ply: phase4/data/10F/point_cloud.ply
out_dir: phase4/data/10F/job_s25_out
```

### render_fps_video.py（NPZ直読みFPS動画一括生成。feat-027/029/030/031/040）

リフトアップ済み3DキーポイントNPZ（`npz_to_c3d.py` 入力と同一フォーマット。`filter_npz.py` で平滑化済みを想定）から、頭部7点（LEye/REye/LEar/REar/Nose/Head/Neck）でFPSカメラポーズを計算し、3DGS（PLY）をレンダリングして1本のMP4を生成する。Blender・C3D 工程は不要。頭部7点が `joint_names` にない NPZ はエラー終了する。

- カメラ位置=両目中点、向き=一次視線（`fps_camera_pose.py` と同一の数式。旧Blenderパイプラインとの等価性検証済み）
- 内部パラメータは Calib_scene.toml 型 TOML から `--camera` で選択（ピンホール。歪み係数は無視。width/height は偶数必須）
- 頭部7点に NaN があるフレームと縮退フレームは黒画面で出力し、タイムライン（動画時刻=実時刻）を維持する
- チャンク（既定10000フレーム）単位の区間MP4で生成して最後に連結。中断後は同じコマンドの再実行で完成済みチャンクをスキップして再開（破損チャンクは ffprobe 検査で検出して作り直し。パラメータ変更時はエラー、`--overwrite` で作り直し）
- `--gpus` でチャンクを複数ワーカープロセスに動的分配して並列レンダリング（feat-030）。カンマ区切りリストの要素数=ワーカー数、各要素=そのワーカーのGPU ID（同一IDの繰り返しで同一GPUに複数ワーカー可）。未指定なら従来どおり直列。直列⇔並列をまたぐ再開可。ワーカー失敗時は即時中止（完成済みチャンクは保持され再実行で再開）
- MP4 生成成功時に `<MP4名>_info.txt`（例: `test_fps.mp4` → `test_fps_info.txt`）を自動保存（feat-031）。記載: 動画ファイル名・総所要時間・描画フレーム平均・総フレーム数・フレームレート・NaN黒フレーム数/番号・縮退黒フレーム数/番号・解像度。黒フレーム番号は frame_id 基準の連続区間圧縮（0件は `なし`）
- `--start-frame` / `--end-frame` で MP4 / ポーズダンプの対象を NPZ の frame_id 範囲（両端含む）に絞れる（feat-040）。範囲が frame_ids からはみ出した分は無視し、重なりが無ければエラー。`--output` 省略時の出力名は実際の範囲入りの `<NPZ名>_fps_<最小>-<最大>.mp4`

```bash
# MP4 生成
TORCH_CUDA_ARCH_LIST="9.0+PTX" uv run python render_fps_video.py data/<PLY> data/<NPZ> \
    --toml data/Calib_FPSCamera.toml --camera FPSCamera --fps 30

# 並列レンダリング（feat-030。例: GPU 0 に2ワーカー。単一GPUで実測 約1.47倍）
TORCH_CUDA_ARCH_LIST="9.0+PTX" uv run python render_fps_video.py data/<PLY> data/<NPZ> \
    --toml data/Calib_FPSCamera.toml --camera FPSCamera --fps 30 --gpus 0,0

# フレーム範囲指定（feat-040。frame_id 1〜900 → <NPZ名>_fps_1-900.mp4）
TORCH_CUDA_ARCH_LIST="9.0+PTX" uv run python render_fps_video.py data/<PLY> data/<NPZ> \
    --toml data/Calib_FPSCamera.toml --camera FPSCamera --fps 30 --start-frame 1 --end-frame 900

# 設定YAMLで実行（feat-029。CLI 指定が YAML を上書き）
TORCH_CUDA_ARCH_LIST="9.0+PTX" uv run python render_fps_video.py --config data/run_fps.yaml

# ポーズのみJSONダンプ（GPU不要）/ デバッグ静止画（それぞれ排他モード）
uv run python render_fps_video.py data/<PLY> data/<NPZ> --toml <TOML> --camera <名前> --fps 30 --dump-poses poses.json
```

| オプション | 既定値 | 説明 |
|---|---|---|
| `--toml` | （必須※） | Calib_scene.toml 型 TOML パス |
| `--camera` | （必須※) | TOML 内のカメラ名 |
| `--fps` | （必須※） | フレームレート（NPZに記録がないため必須） |
| `--output` | `<NPZ名>_fps.mp4` | 最終MP4パス（NPZと同ディレクトリ。範囲指定時は `<NPZ名>_fps_<最小>-<最大>.mp4`） |
| `--gpu` | `0` | 直列モードで使用するGPU ID（単一。`--gpus` と併用不可） |
| `--gpus` | なし | 並列モード。ワーカーのGPU IDリスト（カンマ区切り、要素数=ワーカー数。例 `0,0`=GPU 0 に2ワーカー、`0,1,2`=3GPUに1ワーカーずつ。MP4モード専用、`--gpu` と併用不可） |
| `--chunk-size` | `10000` | チャンクのフレーム数（再開の単位） |
| `--crf` / `--preset` | `18` / `medium` | libx264 エンコード設定 |
| `--overwrite` | OFF | チャンクディレクトリを削除して作り直す |
| `--keep-chunks` | OFF | 連結後もチャンクディレクトリを残す |
| `--start-frame` / `--end-frame` | なし（NPZ の最初 / 最後） | MP4 / ポーズダンプの対象フレーム範囲（frame_id 基準・両端含む・片方だけ可。`--still-range` と併用不可。feat-040） |
| `--still-range START END` | なし | デバッグ静止画モード（排他。frame_id 基準・両端含む。`--still-dir` 必須） |
| `--dump-poses PATH` | なし | ポーズダンプモード（排他。c2w を JSON 出力、GPU不要） |
| `--config PATH` | なし | 設定YAML（フラット `key: value`。キーは CLI 名のハイフン→アンダースコア。※必須項目は YAML でも指定可） |

設定YAMLの例:

```yaml
ply_path: data/point_cloud.ply
npz_path: data/session001_filtered.npz
toml: data/Calib_FPSCamera.toml
camera: FPSCamera
fps: 30
output: data/session001_fps.mp4
# gpus: 0,0    # 並列レンダリング（feat-030。gpu キーとは併用不可）
# start_frame: 1   # フレーム範囲（feat-040。任意）
# end_frame: 900
```

## テスト

```bash
uv run pytest -v
```
