# bug-009 調査・修正計画（investigation.md）

## イテレーション 0（初版、2026-12-04）

### 0. 範囲と直し方（2026-12-04 ユーザー決定）

- 対象は `phase4/estimate_intrinsics_loop.py` の、ループを始める前の手動点 PnP（feat-041 FR-002）だけ
- 直し方: 外れ値を除かず、全手動点で PnP を解く（ユーザー決定「全点で解く」）。許容幅という値が無くなるため、値を決める実験は行わない
- 解き方: `cv2.solvePnP(SOLVEPNP_SQPNP)` で初期値を求め、それを初期値に `cv2.solvePnP(SOLVEPNP_ITERATIVE, useExtrinsicGuess=True)` で再投影誤差を最小化する（理由は §1.3「解き方の選定」）
- `refine_extrinsics.py`（feat-026）の `pnp_manual` と `PNP_MANUAL_REPROJ_PX = 8.0` は変更しない（K 既知の単独利用では 8 px が根拠どおり。推定ループからの最終精緻化は feat-047 以降 `--init-pose-from-toml` 付きで手動点 PnP を行わない）

### 1.1 不具合の特定

- **対応する要求ID**: feat-041 FR-002（初期外部パラメータの推定）。要求の目的（「初期 TOML の内部パラメータと手動点から PnP で初期外部パラメータを求める」）に対し、受け入れ基準 1 が K 既知用の処理（許容幅 8 px の RANSAC）を指定しているため、初期 TOML の K が概算であるという feat-041 の前提と合わず、正しく対応した手動点でも失敗する。要求の受け入れ基準 1 の誤りとして扱う（bug-008 README「対応範囲」でユーザーが不具合として扱うと決定）
- **対応する設計セクション**: feat-041 design.md §4.2.2（FR-002 初期外部パラメータ）、§8 テスト表の 19
- **現在の動作**: `_run`（estimate_intrinsics_loop.py:466-473）が `refine_extrinsics.pnp_manual(v["p3"], v["p2"], cam0["K"], cam0["D"])` を呼ぶ。`pnp_manual` は `cv2.solvePnPRansac(iterationsCount=1000, reprojectionError=8.0, SOLVEPNP_ITERATIVE)` で inlier を選び、inlier が 4 未満または RANSAC 失敗なら None を返す。None なら `InputError("手動点PnPに失敗しました")` で終了コード 1
- **再現手順**: README.md「再現手順」。morita の 6 点で f = 1171.2（約 8 % 小さい）にすると `pnp_manual` が None を返す。全点の `solvePnP` は成功し、カメラ中心は f = 1275.7 のときと約 0.23 m の差
- **期待する動作**: 初期 TOML の K が概算（Exif の 35mm 換算焦点距離から計算）でも、手動点が正しく対応していれば初期外部パラメータが求まり、ループに進む。ループが K を推定し直す（feat-041 FR-003〜FR-005）
- **エラーメッセージ**: 標準エラーに「エラー: 手動点PnPに失敗しました」、終了コード 1（例外のトレースバックは出ない。`InputError` を `main` が捕捉する）

### 1.2 原因分析

- **原因箇所**: `phase4/estimate_intrinsics_loop.py` の `_run`、`pnp_manual` の呼び出し（:467）。許容幅は `phase4/refine_extrinsics.py` の `PNP_MANUAL_REPROJ_PX = 8.0`（:93）
- **原因の説明**: 8.0 px は feat-026 で K が既知（キャリブレーション済み）の前提で決めた値である（feat-026 design.md §3.1「手動点PnP」行、M4 §5-1）。feat-041 では K が概算のため、焦点距離の誤差がそのまま再投影誤差になる（f = 1171.2 で全点の誤差 7.9〜31.9 px）。さらに手動点は雑に打つ運用で、点自体の誤差も数 px ある（f = 1275.7 でも全点の誤差 2.7〜7.9 px）。RANSAC は 8 px を超える点を外れ値とし、inlier が 4 未満だと失敗する
- **根本原因 or 表面的原因**: 根本原因。K 既知を前提にした外れ値判定を、K を推定するツールの開始点に流用したこと（feat-041 FR-002 受け入れ基準 1）。許容幅を広げる案は、どの値でも「K の誤差 × 点の雑さ」の組み合わせ次第で失敗が残るため採らない（ユーザー決定）

### 1.3 修正内容

#### 修正の考え方

ループの開始姿勢は、i = 0 の MASt3R のマッチが取れる程度に写真とレンダが重なればよい（morita では開始姿勢がループの結果から約 1.4 m 離れていても収束した。feat-047 README）。全手動点で解けば、K の誤差と点の雑さは姿勢の誤差として全点に分散し、RANSAC のように「inlier が足りない」で失敗することはない。名前の付け間違いの検出は、推定ウィザードの確認画像（feat-045 / feat-046）に任せる。

#### 解き方の選定（2026-12-04 の確認。GPU 不要）

`cv2.solvePnP(SOLVEPNP_ITERATIVE)` を初期値なしで呼ぶと、非同一平面の点では DLT で初期値を作る。DLT は 6 点以上が必要で、手動点が最小の 6 点のときは点の誤差に非常に弱い。合成データ（§1.5 の共通データ。真のカメラ中心との距離で比較）で次を確かめた:

| 条件 | DLT → ITERATIVE | SQPnP → ITERATIVE | EPnP → ITERATIVE |
|---|---|---|---|
| 誤差なし | 0.000 m | 0.000 m | 0.000 m |
| 1 点を (+20, 0) px ずらす | **12.674 m** | 0.186 m | 0.186 m |
| f を 1180 にした K（約 8 % 小さい） | 0.458 m | 0.458 m | 0.458 m |
| 全点に正規ノイズ σ = 3 px（200 回。中央値 / 最大） | 0.075 / **12.756 m** | 0.074 / 0.221 m | 0.074 / 0.221 m |
| 全点に正規ノイズ σ = 8 px（200 回。中央値 / 最大） | 0.254 / **6.0×10⁶ m** | 0.200 / 0.579 m | 0.200 / 0.579 m |

morita の実データ（f = 1275.7 と 1171.2）では 3 つとも同じ姿勢・同じ誤差になった（README「再現手順」の表の値）。SQPnP と EPnP は同じ結果だったため、大域最適解を求める SQPnP（OpenCV 4.5.3 以降。決定的で乱数を使わない）を採る。SQPnP は 3 点以上で解ける。

#### 変更対象ファイル

1. `phase4/estimate_intrinsics_loop.py`
   - 関数 `pnp_all_points` を新規に追加する。置き場所は `_out_paths` の定義（:426）の直前
   - `_run` の FR-002 の処理を `pnp_all_points` に置き換え、レポートの行を変える
   - `from refine_extrinsics import (...)` から `pnp_manual,` を削除する（使わなくなるため）
   - モジュール冒頭の docstring の「FR-002: 手動点PnPで初期外部パラメータ」（:4）は変更しない
2. `tests/test_feat041_intrinsics_loop.py`: `pnp_manual` を差し替えている 2 か所（`test_19_not_converged_writes_loop_toml` の :515-516、`_bug006_setup` の :594-595）を、`pnp_all_points` の差し替えに変える
3. `tests/test_feat042_config_yaml.py`: `_loop_setup`（`test_13b_adjust_main` などが使う準備関数）の :546-547 を同様に変える（実装時に、差し替えの場所が `test_13b_adjust_main` の中ではなく `_loop_setup` の中であることを確認して記述を訂正。変更する行は同じ）
4. `tests/test_bug009_loop_initial_pnp.py`: 新規（§1.5）
5. `docs/issues/feat-041-intrinsic-loop-render-match/requirements.md`: FR-002 に注記を追加する（本ステップ3 で反映済み）
6. `docs/issues/feat-041-intrinsic-loop-render-match/design.md`: §4.2.2 を変更し、§8 テスト表の 19 の差し替え属性 `pnp_manual` を `pnp_all_points` に変える。あわせて §4.2.6 の最終精緻化のコマンドに feat-047 の `--init-pose-from-toml` を反映する（文書だけの訂正。本ステップ3 で反映済み）

テスト 2・3 の差し替えは、どちらも次のとおりにする（変更前・変更後）:

```python
# 変更前
    monkeypatch.setattr(eil, "pnp_manual",
                        lambda *a, **k: (np.zeros(3), np.zeros(3), np.arange(6)))
# 変更後
    monkeypatch.setattr(eil, "pnp_all_points",
                        lambda *a, **k: (np.zeros(3), np.zeros(3)))
```

#### 変更しないファイル

- `phase4/refine_extrinsics.py`: `pnp_manual`、`PNP_MANUAL_REPROJ_PX`、`WARN_MANUAL_REPROJ_PX` は変更しない（§0）。`median_reproj_px` はそのまま使う
- `tests/test_feat047_refine_init_pose.py`: `refine_extrinsics.pnp_manual` を直接使うテストで、本修正の影響を受けない
- `phase4/estimate_wizard*.py`: 推定ループを子プロセスとして呼ぶだけで、レポートの行を読まない
- `README.md`: 手動点 PnP の処理と許容幅の記載が無い（`grep -n "手動点PnP\|inlier" README.md` で該当なし）。完了時に README の `estimate_intrinsics_loop.py ほか` の節へ 1 行追記する（「完了処理で更新する文書」）

#### 修正コード

`pnp_all_points`（新規）:

```python
def pnp_all_points(p3: np.ndarray, p2: np.ndarray, K: np.ndarray, D: np.ndarray):
    """bug-009: 全手動点で PnP を解く（外れ値除去なし。初期 TOML の K は概算のため、
    K 既知用の許容幅 8 px の RANSAC〔refine_extrinsics.pnp_manual〕は使わない）。
    SQPnP で初期値を求め、ITERATIVE（LM）で再投影誤差を最小化する
    （初期値なしの ITERATIVE は 6 点の DLT が点の誤差で破綻するため使わない）。
    戻り値: (rvec, tvec)（各 shape (3,) の float64）または None"""
    try:
        ok, rvec, tvec = cv2.solvePnP(p3, p2, K, D, flags=cv2.SOLVEPNP_SQPNP)
        if not ok:
            return None
        ok, rvec, tvec = cv2.solvePnP(p3, p2, K, D, rvec=rvec, tvec=tvec,
                                      useExtrinsicGuess=True, flags=cv2.SOLVEPNP_ITERATIVE)
    except cv2.error:
        return None
    if not ok:
        return None
    rvec = np.asarray(rvec, dtype=np.float64).flatten()
    tvec = np.asarray(tvec, dtype=np.float64).flatten()
    if not (np.all(np.isfinite(rvec)) and np.all(np.isfinite(tvec))):
        return None
    return rvec, tvec
```

`_run` の FR-002（変更前、:466-473）:

```python
    # FR-002
    res = pnp_manual(v["p3"], v["p2"], cam0["K"], cam0["D"])
    if res is None:
        raise InputError("手動点PnPに失敗しました")
    rvec0, tvec0, inl0 = res
    med0 = median_reproj_px(v["p3"], v["p2"], rvec0, tvec0, cam0["K"], cam0["D"])
    rep.append(f"手動点PnP: 手動点数={len(v['names'])} inlier={len(inl0)} "
               f"median_reproj_px={med0:.3f}")
```

変更後:

```python
    # FR-002（bug-009: 全手動点で解く。外れ値除去なし）
    res = pnp_all_points(v["p3"], v["p2"], cam0["K"], cam0["D"])
    if res is None:
        raise InputError("手動点PnPに失敗しました")
    rvec0, tvec0 = res
    med0 = median_reproj_px(v["p3"], v["p2"], rvec0, tvec0, cam0["K"], cam0["D"])
    rep.append(f"手動点PnP: 手動点数={len(v['names'])} 全点使用（外れ値除去なし） "
               f"median_reproj_px={med0:.3f}")
```

エラーの文言・終了コード（1）は変えない。

#### 修正が設計書に沿っているか

feat-041 design.md §4.2.2 と requirements.md FR-002 受け入れ基準 1 は `pnp_manual` を使うと定めており、本修正はこれと矛盾する。そのため両文書を本ステップ3 で次のとおり変更した:

- requirements.md FR-002: 受け入れ基準 1 の直後に bug-009 の注記を追加（受け入れ基準の本文は当時の記録として残す。bug-008 と同じ書き方）
- design.md §4.2.2: 本文を `pnp_all_points` を呼ぶ内容に書き換え、bug-009 で変えたことを明記。§8 テスト表の 19 の差し替え属性を `pnp_all_points` に変更
- design.md §4.2.6（本件の不具合とは別の記載漏れ）: 最終精緻化の呼び出しコマンドに feat-047 の `--init-pose-from-toml` が反映されていなかったため、コマンドに追加し注記を付けた（codex-02 指摘 1。コードは feat-047 で変更済みで、本件ではコードを変えない）

#### 完了処理で更新する文書（ステップ8。Claude Code 本体が行う）

- `README.md` の `estimate_intrinsics_loop.py ほか` の節: 「ループの開始姿勢は全手動点の PnP で求める（外れ値を除かない。名前の付け間違いは開始姿勢を崩すので確認画像で確かめる）。bug-009」を 1 行追加
- `CLAUDE.md` のディレクトリ構成の `estimate_intrinsics_loop.py` の説明に「開始姿勢は全手動点の PnP〔bug-009〕」を追記
- `docs/BACKLOG.md`（Closed）、`docs/CHANGELOG.md`、本案件の README.md のステータス

### 1.4 影響範囲

- **他の機能への影響**:
  - 推定ループの開始姿勢が変わる。RANSAC で外れ値が出ていなかった入力（10F は inlier 6/6）では、`pnp_manual` の結果（inlier で `solvePnP` 精密化）とほぼ同じ姿勢になる。外れ値が出ていた入力（morita は inlier 5/6）では開始姿勢が変わり、ループの結果（f など）がわずかに変わりうる
  - 推定ウィザード（feat-045 / feat-046）は推定ループを呼ぶだけで、影響は上と同じ
  - ループのレポートの「手動点PnP:」の行の書式が変わる（「inlier=N」→「全点使用（外れ値除去なし）」）
- **リグレッションリスク**:
  - 名前の付け間違いがある入力: 従来は RANSAC が外していた点が開始姿勢を崩し、ループが失敗（終了コード 3）または別の解に収束しうる。ユーザー決定で受け入れる（確認画像で防ぐ）
  - 手動点がすべて同一平面上: SQPnP は同一平面の点でも解ける
  - `pnp_manual` を差し替えていた既存テスト 3 か所: §1.3 のとおり変更する。差し替えないと `monkeypatch.setattr` が存在しない属性で失敗する

### 1.5 確認方法

#### 自動テスト（`tests/test_bug009_loop_initial_pnp.py`、GPU・実データ不要）

共通の合成データ: 3D 点 6 個 `P = [(0,0,5), (1,0,6), (0,1,5.5), (1,1,7), (-1,0.5,6.5), (0.5,-1,5)]`（非同一平面）、K = [[1280,0,960],[0,1280,540],[0,0,1]]、D = 0（4 要素）、真の姿勢 rvec = (0.05, −0.03, 0.02)、tvec = (0.1, −0.2, 0.3)。2D 点は `cv2.projectPoints` で作る。

| # | 対象 | 内容 | 期待 |
|---|---|---|---|
| 1 | `pnp_all_points` | 合成データをそのまま解く | 戻り値が (rvec, tvec)、各 shape (3,)・float64。真の姿勢と各成分 1e-6 以内 |
| 2 | `pnp_all_points` | 合成データで、f だけを 1180（約 8 % 小さい）にした K で解く | None ではない。全 6 点の再投影誤差を `refine_extrinsics.median_reproj_px` と同じ計算で求めたとき、すべて有限 |
| 3 | `pnp_all_points` | 合成データの 2D 点のうち 1 点目（`P[0]` に対応）を (+20, 0) px ずらして解く | None ではない。カメラ中心（`-R.T @ tvec`、R は `cv2.Rodrigues(rvec)`）と真のカメラ中心の距離が 1e-4 m より大きく 0.5 m 未満（外れ値を除かず全点を使い、かつ破綻しないことの確認。確認時の値は 0.186 m。同じデータで `refine_extrinsics.pnp_manual` は 1 点目を外して真の姿勢を 1e-6 以内で返す） |
| 4 | `pnp_all_points` | `monkeypatch.setattr(eil.cv2, "solvePnP", lambda *a, **k: (False, np.zeros((3,1)), np.zeros((3,1))))`（SQPnP の段で失敗） | None |
| 4b | `pnp_all_points` | `cv2.solvePnP` を、1 回目は `(True, np.zeros((3,1)), np.ones((3,1)))`、2 回目は `(False, np.zeros((3,1)), np.ones((3,1)))` を返すものに差し替え（ITERATIVE の段で失敗）。呼び出しの `flags` を記録する | None。記録した `flags` が順に `cv2.SOLVEPNP_SQPNP`、`cv2.SOLVEPNP_ITERATIVE` で、2 回目は `useExtrinsicGuess=True` |
| 5 | `pnp_all_points` | `cv2.solvePnP` を、常に `(True, np.full((3,1), np.nan), np.zeros((3,1)))` を返すものに差し替え | None |
| 6 | `pnp_all_points` | `cv2.solvePnP` を、`cv2.error("x")` を送出するものに差し替え | None（例外を外に出さない） |
| 7 | `main`（レポートの行） | `tests/test_feat041_intrinsics_loop.py` の `_bug006_setup` と同じ差し替え（変更後の `pnp_all_points` の差し替えを含む）で `main` を呼ぶ。引数は `_bug006_args` と同じ作り方 | 終了コード 3（`_bug006_setup` のモックは未収束）。`{camera}_loop_report.txt` に「手動点PnP: 手動点数=6 全点使用（外れ値除去なし） median_reproj_px=0.000」の行がある |
| 8 | `main`（失敗時） | 7 と同じで、`pnp_all_points` を None を返すものに差し替える | 終了コード 1。標準エラーに「手動点PnPに失敗しました」 |

テスト 7・8 は `from test_feat041_intrinsics_loop import _bug006_setup, _bug006_args` で import して使う（`tests/test_feat047_refine_init_pose.py` が同じ import をしている。`sys.path` への `phase4` の追加も同ファイルに倣う）。テスト 7 の出力先は `tmp_path / "out"`（存在しないパス）、カメラ名は `camA`、レポートは `tmp_path / "out" / "camA_loop_report.txt"`。テスト 8 で `pnp_all_points` を None を返すものに差し替えるのは `_bug006_setup` の呼び出しの後（`_bug006_setup` が `pnp_all_points` を差し替えるため）。

全体を `uv run pytest -v` で実行し、結果を `tests/results/bug-009_test_result.txt` に保存する。§1.3 の 3 か所以外の既存テストは変更せずに通ること。

#### 動作確認（実データ。ステップ6 でサブエージェントが実行する。GPU を使う）

既存のファイルは上書き・削除しない。出力先（下の `out_bug009`、`phase4/data/EIL/bug009-check/`）が存在すれば中断して報告する。判定基準は実行前に次のとおり定める（事後に変えない）。

```bash
# (a) morita、初期 TOML そのまま（f = 1275.7）
TORCH_CUDA_ARCH_LIST="9.0+PTX" uv run --project phase4 python phase4/estimate_intrinsics_loop.py \
  --config phase4/data/EIL/202612003-01/job.yaml \
  --out-dir phase4/data/EIL/202612003-01/out_bug009
echo "a exit=$?"

# (b) morita、初期焦点距離を 1171.2 にした初期 TOML（bug-008 修正前の値。不具合の再現条件）
mkdir phase4/data/EIL/bug009-check
sed 's/1275\.710654032817/1171.2/g' phase4/data/EIL/202612003-01/init.toml > phase4/data/EIL/bug009-check/init_f1171.toml
grep -n "^matrix" phase4/data/EIL/bug009-check/init_f1171.toml
TORCH_CUDA_ARCH_LIST="9.0+PTX" uv run --project phase4 python phase4/estimate_intrinsics_loop.py \
  --config phase4/data/EIL/202612003-01/job.yaml \
  --init-toml phase4/data/EIL/bug009-check/init_f1171.toml \
  --out-dir phase4/data/EIL/bug009-check/out_f1171
echo "b exit=$?"

# (c) 10F（RANSAC で外れ値が出ていなかった入力）
TORCH_CUDA_ARCH_LIST="9.0+PTX" uv run --project phase4 python phase4/estimate_intrinsics_loop.py \
  --config phase4/data/EIL/feat046-check/job.yaml \
  --out-dir phase4/data/EIL/feat046-check/out_bug009
echo "c exit=$?"
```

(b) の `grep` の出力が `matrix = [[1171.2, 0.0, 960.0], [0.0, 1171.2, 540.0], [0.0, 0.0, 1.0]]` でなければ、推定を実行せずに中断して報告する。

判定基準（すべて満たせば合格）:

1. (a)(b)(c) とも終了コード 0
2. (a)(b)(c) とも、ループのレポートに「手動点PnP: 手動点数=6 全点使用（外れ値除去なし）」の行がある
3. (a)(b)(c) とも、評価（`{camera}_eval.txt`）の判定が合格

記録するだけで合否に使わない値: 各実行の手動点 PnP の `median_reproj_px`、ループの反復数と最終の f・cx・cy・k1・k2、評価の median・valid_ratio、手動点警告の有無。比較のため、(a) は `phase4/data/EIL/202612003-01/out_manual/`、(c) は `phase4/data/EIL/feat046-check/out_feat047/` の同じ値を並べる。

結果は `docs/issues/bug-009-loop-initial-pnp-tolerance/verification.md` に記録する（数値は各レポートからそのまま書き写す）。判定基準を満たさない場合は、回避策を入れずに中断して報告する。

#### 手動テスト（ステップ7。ユーザーが実行する）

1. 不具合の再現条件（初期焦点距離 1171.2）で推定を実行する。出力先は新しいパスにする

   ```bash
   TORCH_CUDA_ARCH_LIST="9.0+PTX" uv run --project phase4 python phase4/estimate_intrinsics_loop.py \
     --config phase4/data/EIL/202612003-01/job.yaml \
     --init-toml phase4/data/EIL/bug009-check/init_f1171.toml \
     --out-dir phase4/data/EIL/bug009-check/out_manual
   echo "exit=$?"
   ```

   合格条件: 「エラー: 手動点PnPに失敗しました」で止まらず、終了コード 0 で評価まで進み、評価が合格
