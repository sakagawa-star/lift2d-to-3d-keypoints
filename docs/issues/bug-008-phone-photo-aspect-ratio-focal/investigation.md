# bug-008 調査・修正計画（investigation.md）

## イテレーション 0（初版、2026-12-03）

### 0. 範囲（2026-12-03 ユーザー決定）

- 対象は Galaxy S25 で撮影できる縦横比のうち、**手元に原本がある 4:3（4000x3000）と 16:9（4000x2252）**。Galaxy S25 が手元に無く新しく撮影できないため、手元にある写真だけで進める（ユーザー指示）
- フル比率（16:9 より横長）: 原本が無く、画素サイズも分からないため対象外。現在の動作（`compute_crop` が「高さ … が 16:9 の切り抜き高さ … 未満です」で終了コード 1）を変えない
- 1:1: 原本が無く、設定の有無も確認できていないため対象外。現在の動作（`validate_exif` が「縦長または正方形の画像です」で終了コード 1）を変えない
- 手動点 PnP の許容幅（`refine_extrinsics.PNP_MANUAL_REPROJ_PX = 8.0`）は本案件では変更しない（後の別案件 bug-009 の予定。2 つを同時に直すと検証が難しいため。ユーザー指示）

### 1.1 不具合の特定

- **対応する要求ID**: feat-041 requirements.md FR-001（写真の前処理と初期内部パラメータ TOML の作成）。受け入れ基準 2 で 16:9 設定で撮影した 4000x2252 の原本を扱うことが要求されている。初期 TOML は「推定の初期値」として使われ、後段の手動点 PnP（feat-041 FR-002、`refine_extrinsics.pnp_manual`）がこの焦点距離で解ける精度を前提にしている
- **要求仕様書の不備**: 同じ FR-001 の受け入れ基準 3 は、初期焦点距離を「35mm 換算焦点距離 × 原本の対角画素数 / 43.27 × 1920 / 原本の幅」と定めている。この式は 35mm 換算焦点距離が**原本の画像の対角**を基準にしていると仮定しており、4:3 の原本でしか正しい値にならない。コードは受け入れ基準 3 どおりに実装されているため、本不具合は要求仕様書の式の誤りに起因する。要求は既に存在する（受け入れ基準 2 で 16:9 の原本を扱う）ため、機能追加ではなく不具合として扱い、受け入れ基準 3 の修正案を 1.3 に示す
- **対応する設計セクション**: feat-041 design.md §4.1 の手順 5「初期焦点距離 `f = f35 * hypot(W, H) / 43.27 * (1920 / W)`（`initial_focal_px`）」
- **現在の動作**: Galaxy S25 で 16:9 に設定して撮影した原本（4000x2252、Exif の 35mm 換算焦点距離 23）を前処理すると、初期焦点距離が f = 1171.196984839466 になる。同じ端末の 4:3 の原本（4000x3000、35mm 換算 23）では f = 1275.710654032817 になる。焦点距離を変えずに縦横比だけを変えた写真で、初期焦点距離が約 8.2% 小さくなる
- **期待する動作**: 同じ端末・同じレンズで撮影した写真は、縦横比（4:3・16:9）によらず、前処理後画像（1920x1080）での初期焦点距離が同じ値になる（4000 幅の 4:3・16:9 の原本ではどちらも 1275.710654032817）
- **再現手順（2026-12-03 に実行して確認）**:
  1. 原本 `phase4/data/morita/20261125_233303.jpg`（Galaxy S25、4000x2252、Exif の FocalLength 5.4、FocalLengthIn35mmFilm 23）を使う
  2. `uv run --project phase4 python phase4/estimate_wizard_step1.py` で前半を実行する（作業フォルダ名 `202612003-01`、カメラ名 `galaxy_s25`）
  3. 2D 点 CSV `phase4/data/morita/points_2d.csv`（6 点）、3D 基準点 CSV `phase4/data/morita/kijunten_locations.csv`、PLY `phase4/data/morita/point_cloud.ply` を答えて、`TORCH_CUDA_ARCH_LIST="9.0+PTX" uv run --project phase4 python phase4/estimate_wizard_step2.py` で後半を実行する
  4. 前処理の出力が「初期焦点距離 f = 1171.196984839466」になり、推定が「エラー: 手動点PnPに失敗しました」で終了コード 1 になる。ループレポート `phase4/data/EIL/202612003-01/out/galaxy_s25_loop_report.txt` の末尾は「終了状態: エラー（手動点PnPに失敗しました）」
- **エラーメッセージ**（トレースバックは出ない。`estimate_intrinsics_loop.py` が `InputError` を捕まえて終了コード 1 を返す）:

  ```
  PLY読み込み中...
  エラー: 手動点PnPに失敗しました
  レポート: /home/sakagawa/git/lift2d-to-3d-keypoints/phase4/data/EIL/202612003-01/out/galaxy_s25_loop_report.txt
  ```

### 1.2 原因分析

- **原因箇所**: `phase4/prepare_phone_photo.py` の `initial_focal_px`

  ```python
  def initial_focal_px(f35: float, width: int, height: int, out_w: int = OUT_W) -> float:
      """初期焦点距離[px]（前処理後画像基準）"""
      return f35 * math.hypot(width, height) / DIAG_35MM * (out_w / width)
  ```

- **原因の説明**: 35mm 換算焦点距離は「35mm 判の対角 43.27 mm に対して、ある画面の対角がどれだけか」で決まる値で、どの画面を基準にしたかが値に含まれる。現在の式はその基準を**原本の画像の対角**としている。Galaxy S25 は 4:3 と 16:9 で同じ 35mm 換算値（23）と同じ実焦点距離（5.4 mm）を記録するため、この値は縦横比によらない画面、すなわち**センサー全体の 4:3 の画面**を基準にしている。16:9 の原本は 4:3 の画面の上下を切り落とした画像（幅は同じ 4000 画素）なので、原本の対角は 4:3 の画面の対角より短い（hypot(4000, 2252) = 4590.4 に対して hypot(4000, 3000) = 5000）。そのため、初期焦点距離が 4590.4 / 5000 = 0.918 倍に小さくなる
- **根拠（2026-12-03 に確認）**:

  | 確認したこと | 結果 |
  |---|---|
  | Exif（4:3 の原本 `phase4/data/20261124_152436.jpg`、16:9 の原本 `phase4/data/morita/20261125_233303.jpg`） | どちらも Model「Galaxy S25」、FocalLength 5.4、FocalLengthIn35mmFilm 23。画素サイズは 4000x3000 と 4000x2252（幅が同じ） |
  | 4:3 の原本での推定の収束値（bug-007 investigation.md の再現手順。10F の 4:3 の原本） | f = 1279.99。4:3 の対角で計算した初期値 1275.71 との差は 0.3% |
  | 16:9 の原本の 2D 点 6 点・3D 基準点 6 点に、主点 (960, 540)・歪みなしで、外部パラメータと f を同時に当てはめた値（`scipy.optimize.least_squares`、method='lm'） | f = 1306.1、6 点の再投影誤差 1.6〜6.3 px（RMS 3.6 px）。4:3 の対角で計算した値 1275.71 との差は 2.4%、現在の初期値 1171.20 との差は 11.5% |
  | 同じ 6 点で、本番と同じ条件（`cv2.solvePnPRansac`、iterationsCount=1000、reprojectionError=8.0、SOLVEPNP_ITERATIVE）で f だけを変えて解く | f = 1171.20 は失敗（全点で解いた再投影誤差 7.9〜31.9 px）。f = 1275.71 は成功（inlier 5 点） |

  16:9 の原本が 4:3 の画面からの切り抜き（縮小を含まない）であることは、幅が 4:3 の原本と同じ 4000 画素であることと、上の当てはめの f が 4:3 基準の値に近いことから判断した。端末の内部処理を直接確かめたものではない
- **根本原因 or 表面的原因**: 根本原因。35mm 換算焦点距離の基準の取り違え（要求仕様書 FR-001 受け入れ基準 3 の式）が、16:9 の原本で初期焦点距離を誤る唯一の原因。手動点 PnP の許容幅が狭いこと（bug-009 の予定）は、この誤りで PnP が失敗する結果を強める要因だが、初期焦点距離の誤りそのものの原因ではない
- **切り抜き（`compute_crop`）と 2D 点の変換（`convert_point`）は正しい**: 16:9 の原本で y0 = 1、切り抜き高さ 2250。前処理後の 2D 点の座標を、原本の座標から画素中心規約の式で計算し直した値と一致することを確認した（例: 基準_001 の原本 (465, 1379) → (222.94, 661.18)）

### 1.3 修正内容

#### 修正の考え方

35mm 換算焦点距離の基準を「原本を切り抜く元になった 4:3 の画面」とする。4:3 の画面の大きさは、原本がその画面からの切り抜き（縮小なし）であるとして、原本の幅と高さから次のように決める。

- 4:3 の画面の幅 `ref_w = max(W, H * 4 / 3)`（原本が 4:3 より横長なら原本の幅、4:3 より縦に長い〔幅 ≤ 高さ × 4/3〕なら高さの 4/3）
- 4:3 の画面の対角 `ref_diag = ref_w * 5 / 4`（= hypot(ref_w, ref_w × 3/4)）

本案件で確かめるのは 4:3 と 16:9 の原本だけである。4:3 より縦に長い横長の原本（例: 5:4）にも同じ式が適用されるが、そのような原本は Galaxy S25 では撮影できず、確かめていない（1.4 に記載）。

#### 変更対象ファイル

コード（ステップ6 で Sonnet サブエージェントが変更する）:

1. `phase4/prepare_phone_photo.py`: `initial_focal_px` の式と docstring を変える（後述の修正コード）。シグネチャ・呼び出し側（`_run` の手順 5）・`DIAG_35MM` は変えない。`math` の import は `initial_focal_px` 以外（`load_photo_info` の `math.isfinite`）でも使うため残す
2. `tests/test_bug008_aspect_focal.py`（新規）: 1.5 のテスト 1〜4 を追加する

設計書（本計画の保存と同時に反映する。ステップ3）:

3. `docs/issues/feat-041-intrinsic-loop-render-match/requirements.md` FR-001: 受け入れ基準 3 の直後（受け入れ基準 4 の前）に次の注記を追加する。受け入れ基準 3 の本文は当時の記録として残す

   ```
     > **注記（bug-008、2026-12-03）**: 受け入れ基準 3 の式は、35mm 換算焦点距離が原本の対角を基準にしていると仮定しており、4:3 以外の原本（16:9 など）で初期焦点距離が小さすぎる値になる不具合があった。現在の式は「35mm 換算焦点距離 × 4:3 の画面の対角画素数 / 43.27 × 1920 / 原本の幅」。4:3 の画面は原本を切り抜く元になった画面で、幅は max(原本の幅, 原本の高さ × 4/3)、対角はその 5/4。4:3 の原本では従来と同じ値になる。詳細は `docs/issues/bug-008-phone-photo-aspect-ratio-focal/` を参照
   ```

4. `docs/issues/feat-041-intrinsic-loop-render-match/design.md` §4.1 手順 5: 「5. 初期焦点距離 `f = f35 * hypot(W, H) / 43.27 * (1920 / W)`（`initial_focal_px`）」を次に置き換える

   ```
   5. 初期焦点距離 `f = f35 * ref_diag / 43.27 * (1920 / W)`（`initial_focal_px`）。`ref_w = max(W, H * 4 / 3)`、`ref_diag = ref_w * 5 / 4`。35mm 換算焦点距離は、原本を切り抜く元になった 4:3 の画面（スマートフォンのセンサー全体）の対角を基準にした値とみなす（Galaxy S25 は 4:3 と 16:9 で同じ 35mm 換算値を記録する）。4:3 の原本では `hypot(W, H)` と同じ値。bug-008 で変更（変更前は `f = f35 * hypot(W, H) / 43.27 * (1920 / W)`）
   ```

   §8 テスト設計のテスト 2 は変えない（4000x3000 の期待値は変わらない）

#### 変更しないファイル

- `phase4/estimate_wizard.py`（`estimate_wizard_step1.py`・`estimate_wizard_step2.py` を含む）: `compute_crop` だけを使い、`initial_focal_px` を使わない。範囲画像・打てる範囲の表示は切り抜きで決まり、本修正で変わらない
- `phase4/extract_photo_info.py`: Exif の 35mm 換算値をそのまま写真情報ファイルに書く。値の意味の解釈は前処理側で行うため変えない
- `phase4/prepare_phone_photo.py` の `compute_crop`・`convert_point`・`validate_exif`: 切り抜きと座標変換は正しい（1.2）。フル比率・1:1 は対象外（0）
- `phase4/estimate_intrinsics_loop.py`・`phase4/refine_extrinsics.py`: 手動点 PnP の許容幅は bug-009 の予定
- 既存テスト（`tests/test_feat041_intrinsics_loop.py` のテスト 2・前処理の通しテスト、`tests/test_feat044_photo_info.py` のテスト）: いずれも 4:3 の原本（4000x3000、64x48）で、期待値は変わらない
- `docs/issues/feat-044-remove-expect-exif-options/design.md`: 手順 5 の記述は `initial_focal_px(f35, width, height, OUT_W)` の呼び出しだけで、式を書いていない

#### 修正コード

修正前:

```python
def initial_focal_px(f35: float, width: int, height: int, out_w: int = OUT_W) -> float:
    """初期焦点距離[px]（前処理後画像基準）"""
    return f35 * math.hypot(width, height) / DIAG_35MM * (out_w / width)
```

修正後:

```python
def initial_focal_px(f35: float, width: int, height: int, out_w: int = OUT_W) -> float:
    """初期焦点距離[px]（前処理後画像基準）。

    35mm 換算焦点距離は、原本を切り抜く元になった 4:3 の画面（スマートフォンのセンサー全体）の
    対角を基準にした値とみなす（Galaxy S25 は 4:3 と 16:9 で同じ 35mm 換算値を記録する）。
    4:3 の画面の幅は max(幅, 高さ×4/3)、対角はその 5/4。4:3 の原本では hypot(幅, 高さ) と同じ（bug-008）"""
    ref_w = max(width, height * 4 / 3)
    ref_diag = ref_w * 5 / 4
    return f35 * ref_diag / DIAG_35MM * (out_w / width)
```

- 4000x3000: `ref_w = max(4000, 4000.0) = 4000`、`ref_diag = 5000.0`（変更前の `hypot(4000, 3000) = 5000.0` と同じ）
- 4000x2252: `ref_w = max(4000, 3002.67) = 4000`、`ref_diag = 5000.0`。f = 1275.710654032817（4:3 の原本と同じ）
- 64x48（既存テストの画像）: `ref_w = 64`、`ref_diag = 80.0`（変更前と同じ）

#### 修正が設計書に沿っているか

設計書（feat-041 design.md §4.1 手順 5）と要求仕様書（FR-001 受け入れ基準 3）の式そのものを変える修正である。変更案は上の 3・4 で、本計画の保存と同時に反映する。

#### 完了処理で更新する文書（ステップ8。Claude Code 本体が行う）

- `README.md`: `estimate_intrinsics_loop.py ほか` の節の写真情報ファイルの説明（「- 写真情報ファイル（feat-044）: …」の項目）の末尾に、次の 1 文を追加する: 「`focal_length_35mm` は、スマートフォンのセンサー全体（4:3）を基準にした 35mm 換算焦点距離（Exif に記録される値）。16:9 で撮った写真でも 4:3 のときと同じ値を書く（前処理が縦横比を考慮して画素単位の焦点距離に直す。bug-008）」。現在の README には初期焦点距離の式は書かれていないため、ほかの箇所は変えない
- `docs/BACKLOG.md`・`docs/CHANGELOG.md`・本案件の README.md のステータス

### 1.4 影響範囲

- **他の機能への影響**:
  - 4:3 の原本（これまでの検証データ・作業フォルダすべて）: 初期焦点距離は変更前とビット単位で同じ。前処理・推定の結果は変わらない
  - 16:9 の原本: 初期焦点距離が 1171.20 → 1275.71 に変わる（4000 幅の場合）。既存の作業フォルダ `phase4/data/EIL/202612003-01/` の `init.toml` は、前処理を `--overwrite` 付きで実行し直すまで古い値のまま
  - 4:3 より縦に長い横長の原本（例: 3750x3000 の 5:4）: 初期焦点距離が変わる（3750x3000 で変更前 hypot = 4802.3 → 変更後 ref_diag = 5000.0）。Galaxy S25 では撮影できない縦横比で、確かめていない
  - 写真情報ファイルを手で書く場合: `focal_length_35mm` はセンサー全体（4:3）基準の値を書く（README に追記する）
  - 推定ウィザード: 前処理を子プロセスで実行するだけで、初期焦点距離を表示・使用しないため変更不要
- **リグレッションリスク**:
  - 4:3 の原本で浮動小数点の結果が変わる可能性: `max(4000, 3000 * 4 / 3)` は `3000 * 4 / 3 = 4000.0` で、`4000 * 5 / 4 = 5000.0`。変更前の `math.hypot(4000, 3000) = 5000.0` と同じ値になる。テスト 2 で確認する
  - 高さが 4 の倍数でない 4:3 に近い原本（例: 4000x2999）: `ref_w = max(4000, 3998.67) = 4000` で、変更前（hypot = 4999.4）と 0.012% 異なる。推定の初期値としての影響は無視できる

### 1.5 確認方法

#### 自動テスト（`tests/test_bug008_aspect_focal.py`、GPU・実データ不要）

| # | 対象 | 内容 | 期待 |
|---|---|---|---|
| 1 | `initial_focal_px` | f35=23、4000x2252（16:9） | `23 * 5000 / 43.27 * 0.48` と 1e-9 以内で一致 |
| 2 | `initial_focal_px` | f35=23、4000x3000（4:3） | `23 * math.hypot(4000, 3000) / 43.27 * 0.48` と 1e-9 以内で一致（変更前の式と同じ値） |
| 3 | `initial_focal_px` | f35=23、3750x3000（5:4。4:3 より縦に長い） | `23 * 5000 / 43.27 * (1920 / 3750)` と 1e-9 以内で一致 |
| 4 | `prepare_phone_photo.main`（前処理の通し） | `tests/test_feat041_intrinsics_loop.py` の `test_7d_prepare_png` と同じ作り方で、次の点だけを変える: 画像は 64x36（16:9。`np.random.default_rng(0).integers(0, 255, (36, 64, 3), dtype=np.uint8)`）、`read_exif` の差し替えの `Size` は (64, 36)、2D 点 CSV は `P0`〜`P5`（camA、X = 10 + k×8、Y = 12 + k×4。すべて切り抜き範囲内）の 6 行だけ（`OUT`・`OTHER` の行は入れない）。写真情報ファイルは `focal_length_35mm: 24` | 終了コード 0。初期 TOML の fx が `24 * 80 / 43.27 * 30` と 1e-6 以内で一致（64x48 の 4:3 の画像と同じ値） |

全体を `uv run pytest -v` で実行し、結果を `tests/results/bug-008_test_result.txt` に保存する。既存テストはすべて変更せずに通ること。

#### 動作確認（実データ。ステップ6 でサブエージェントが実行する）

1. **4:3 の原本で値が変わらないこと**: `phase4/data/10F/feat045_check/job/` の入力（原本・写真情報ファイル・原座標の 2D 点 CSV）で、出力先だけを新しい一時ディレクトリ（`/tmp/claude-1000/` 配下の scratchpad など、リポジトリ外）にして前処理を実行し、出力した初期 TOML が `phase4/data/10F/feat045_check/job/init.toml` とバイト一致すること

   ```bash
   uv run --project phase4 python phase4/prepare_phone_photo.py \
     --image phase4/data/10F/feat045_check/job/original.jpg \
     --photo-info phase4/data/10F/feat045_check/job/photo_info.yaml \
     --camera s25_20261124_152436 \
     --images-dir {一時ディレクトリ}/images --init-toml {一時ディレクトリ}/init.toml \
     --points-2d-original phase4/data/10F/feat045_check/job/points_2d_original.csv \
     --points-2d {一時ディレクトリ}/points_2d.csv
   cmp {一時ディレクトリ}/init.toml phase4/data/10F/feat045_check/job/init.toml
   ```

2. **16:9 の原本で初期焦点距離が 4:3 と同じになること**: `phase4/data/EIL/202612003-01/` の入力で、出力先だけを新しい一時ディレクトリにして前処理を実行し、標準出力が「初期焦点距離 f = 1275.710654032817」であること（作業フォルダの既存ファイルは上書きしない）

   ```bash
   uv run --project phase4 python phase4/prepare_phone_photo.py \
     --image phase4/data/EIL/202612003-01/original.jpg \
     --photo-info phase4/data/EIL/202612003-01/photo_info.yaml \
     --camera galaxy_s25 \
     --images-dir {一時ディレクトリ}/images --init-toml {一時ディレクトリ}/init.toml \
     --points-2d-original phase4/data/EIL/202612003-01/points_2d_original.csv \
     --points-2d {一時ディレクトリ}/points_2d.csv
   ```

#### 手動テスト（ステップ7。ユーザーが実行する）

1. 作業フォルダ `phase4/data/EIL/202612003-01/` で、前処理を上書き付きで実行し直す

   ```bash
   uv run --project phase4 python phase4/prepare_phone_photo.py --config phase4/data/EIL/202612003-01/job.yaml --overwrite
   ```

   合格条件: 「初期焦点距離 f = 1275.710654032817」が表示される

2. 推定を新しい出力先で実行する

   ```bash
   TORCH_CUDA_ARCH_LIST="9.0+PTX" uv run --project phase4 python phase4/estimate_intrinsics_loop.py --config phase4/data/EIL/202612003-01/job.yaml --out-dir phase4/data/EIL/202612003-01/out_2
   ```

   合格条件: 「エラー: 手動点PnPに失敗しました」で止まらず、ループレポート `phase4/data/EIL/202612003-01/out_2/galaxy_s25_loop_report.txt` に「手動点PnP: 手動点数=6 inlier=…」の行が記録される（手動点 PnP が成功する）

   本案件の合否は手動点 PnP の成否で判定する。その後のループの収束・最終精緻化・重ね合わせ評価の結果は記録するが、本案件の合否には使わない（2D 点が最小の 6 点であり、手動点 PnP の許容幅〔bug-009 の予定〕の影響も受けるため）。それらが失敗した場合は、原因を調べて別案件として扱う
