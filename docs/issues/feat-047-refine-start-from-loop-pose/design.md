# 機能設計書: feat-047 最終精緻化をループ結果の姿勢から始める

要求仕様書: `docs/issues/feat-047-refine-start-from-loop-pose/requirements.md`

## 1. 対応要求マッピング

| 要求 | 設計 |
|---|---|
| FR-001 | §4.1、§4.2、§4.2.1、§4.3 |
| FR-002 | §4.4 |
| NFR-001 | §4.2（指定なしの分岐は現行コードのまま）、§6.1 テスト 5 |
| NFR-002 | §4.2（seed 規則を変えない） |
| NFR-003 | §4.2（チェーン数・反復数を変えない） |

## 2. システム構成

### 2.1 変更対象

| ファイル | 変更 |
|---|---|
| `phase4/refine_extrinsics.py` | 定数 2 個の追加、CLI フラグと設定キーの追加、`process_camera` の開始姿勢の分岐と手動点警告、`decide_acceptance` の自動マッチ点による二峰の仲裁、`main` のヘッダ行と `process_camera` への受け渡し |
| `phase4/estimate_intrinsics_loop.py` | 最終精緻化の subprocess 引数に `--init-pose-from-toml` を追加、手動点警告の書き写しと表示 |
| `tests/test_feat047_refine_init_pose.py` | 新規（§6.1） |
| `tests/test_feat042_config_yaml.py` | テスト 16 の期待コマンドに `--init-pose-from-toml` を追加、`process_camera` の差し替え用関数の引数を追加、`EXPECTED_DEFAULTS["refine"]` に既定値を追加（§6.2） |
| `tests/test_feat041_intrinsics_loop.py` | テスト 28 に引数の確認を 1 行追加（§6.2） |

変更しないもの: `render_keypoints.load_cameras_toml`（入力 TOML の rotation / translation は既に `rvec` / `tvec` として読まれている）、`run_chain`・`cluster_analysis`・`perturb_pose`・`pose_diff`・`median_reproj_px`、前提条件・チェーン・受理判定の定数、`adjust_extrinsics_multiview.py`。

## 3. 技術スタック

変更なし（NumPy・OpenCV。新規ライブラリなし）。

## 4. 詳細設計

### 4.1 定数（`phase4/refine_extrinsics.py`）

`WARN_AREA_RATIO = 0.22` の行の直後に追加する:

```python
WARN_MANUAL_REPROJ_PX = 8.0   # 手動点警告のしきい値[px]（feat-047。PNP_MANUAL_REPROJ_PX と同じ値。暫定・合否に使わない）
MANUAL_WARN_PREFIX = "手動点警告:"  # 手動点警告の行の先頭（estimate_intrinsics_loop.py が検出に使う。feat-047）
```

### 4.2 `process_camera`（`phase4/refine_extrinsics.py`）

シグネチャにキーワード引数を 1 個追加する（既定値 False。既存の呼び出し方はそのまま動く）:

```python
def process_camera(cam_name: str, cam_toml: dict, validated: dict, gaussians,
                   tmp_dir: Path, seed_base_cam: int, report_lines: list,
                   init_pose_from_toml: bool = False) -> dict:
```

#### 開始姿勢（現在の `res_manual = pnp_manual(...)` から `outlier_names` のレポート行までを置き換える）

```python
    if init_pose_from_toml:
        rvec0 = np.asarray(cam_toml["rvec"], dtype=np.float64).reshape(-1)
        tvec0 = np.asarray(cam_toml["tvec"], dtype=np.float64).reshape(-1)
        if (rvec0.shape != (3,) or tvec0.shape != (3,)
                or not np.all(np.isfinite(rvec0)) or not np.all(np.isfinite(tvec0))):
            report_lines.append(
                "入力TOMLの姿勢: 不正（rotation / translation が要素数 3 の有限の数値ではありません）")
            return {"status": "failed", "stage": "入力TOMLの姿勢"}
        report_lines.append("手動点PnP: 実行しない（--init-pose-from-toml）")
        start_label = "入力TOMLの姿勢"
    else:
        res_manual = pnp_manual(p3, p2, K, D)
        if res_manual is None:
            report_lines.append("手動点PnP: 失敗（solvePnPRansac失敗またはinlier<4）")
            return {"status": "failed", "stage": "手動点PnP"}
        rvec0, tvec0, inl = res_manual
        outlier_names = [names[i] for i in range(len(names)) if i not in inl]
        report_lines.append(
            f"手動点PnP: 成功 点数={len(names)} inlier={len(inl)}/{len(names)}"
            + (f" outlier={outlier_names}" if outlier_names else ""))
        start_label = "手動点PnP解"
```

- `else` の中身は現在のコードと同じ（字下げだけが変わる）
- `cam_toml["rvec"]` / `["tvec"]` は `load_cameras_toml` が `np.array(value["rotation"], dtype=np.float64)` で作った配列。`.copy()` は不要（下の `rvec0.copy()` と `perturb_pose` が新しい配列を作り、`cam_toml` を書き換えない）

#### チェーンのレポート行

現在の 2 か所の文字列の「手動点PnP解」を `{start_label}` に置き換える:

```python
                report_lines.append(f"チェーン{cname}: 初期値={start_label}(無摂動)")
                ...
                report_lines.append(
                    f"チェーン{cname}: 初期値={start_label}+摂動{dpos*100:.0f}cm/{dang}°(seed={seed})")
```

指定なしでは `start_label = "手動点PnP解"` なので、行の文字列は現在と同じ（NFR-001）。チェーン数・摂動・`seed_series` は変えない。

#### 前提条件と手動点の記録

前提条件の計算と行（`pose_diff(decision["rvec"], decision["tvec"], rvec0, tvec0)`、「前提条件: 初期解→最終解の差=…」）は変えない。`rvec0` / `tvec0` が開始姿勢になるので、指定時は入力 TOML の姿勢と比べることになる。

`med_final` の行（「手動点再投影中央値: 初期解=… 最終解=…」）の直後、`return {"status": "accepted", ...}` の前に追加する:

```python
    if init_pose_from_toml and med_final > WARN_MANUAL_REPROJ_PX:
        warn = (f"{MANUAL_WARN_PREFIX} 最終解の手動点再投影中央値={med_final:.3f}px > "
                f"{WARN_MANUAL_REPROJ_PX}px（手動点と最終解が食い違っています。"
                f"3D基準点CSV・2D点CSVを確認してください）")
        report_lines.append(warn)
        print(f"  {warn}")
```

- 前提条件違反（`return {"status": "failed", "stage": "前提条件違反"}`）と不受理は、この行より前で返るので、手動点警告は受理したカメラだけに出る
- 判定は `>`（8.0 px ちょうどは警告しない）
- 指定なしでは出さない（NFR-001。指定なしでは前提条件が手動点 PnP の姿勢と比べているため）

### 4.2.1 二峰の仲裁（`decide_acceptance`、`phase4/refine_extrinsics.py`）

シグネチャにキーワード引数を 1 個追加する（既定値 False。既存の呼び出し方はそのまま動く）:

```python
def decide_acceptance(chain_results: list, p3, p2, K, D,
                      arbitrate_by_matches: bool = False) -> dict:
```

`process_camera` の呼び出しを `decide_acceptance(chain_results, p3, p2, K, D, arbitrate_by_matches=init_pose_from_toml)` に変える。

サンプルの RMSE の並び: `all_samples` と同じ順（チェーン A・B・C の順、各チェーンの j=1〜20 の順）に、各チェーンの `r["diags"][1:]` の `"rmse"` を並べる（`run_chain` は `diags[0]` が k=0 の反復、`diags[j]`（j=1〜20）が `samples[j-1]` を求めた反復。3 チェーンとも成立した場合だけここに来るので、各 `diags` は 21 個で、j≥1 はすべて成功した反復の診断値で `"rmse"` を持つ）。

`elif f2 >= F2_BIMODAL:` の分岐を次のように変える（`arbitrate_by_matches=False` の側は現在のコードと同じ）:

```python
    elif f2 >= F2_BIMODAL:
        rest_idx = [i for i in range(n_pool) if i not in set(cluster.tolist())]
        rest = [all_samples[i] for i in rest_idx]
        c2, _, _, (rvec_g, tvec_g), _, _ = cluster_analysis(rest)
        f12 = f_c + len(c2) / n_pool
        if arbitrate_by_matches:
            rmse_all = [d["rmse"] for r in chain_results for d in r["diags"][1:]]
            rmse_f = float(np.median([rmse_all[i] for i in cluster]))
            rmse_g = float(np.median([rmse_all[rest_idx[i]] for i in c2]))
            if f12 >= F12_MIN:
                accepted = True
                if rmse_g < rmse_f:
                    rvec_sol, tvec_sol = rvec_g, tvec_g
                    mode = (f"仲裁成立の二峰(第2峰採用, マッチRMSE中央値 "
                            f"第1={rmse_f:.3f}px 第2={rmse_g:.3f}px)")
                else:
                    mode = (f"仲裁成立の二峰(第1峰採用, マッチRMSE中央値 "
                            f"第1={rmse_f:.3f}px 第2={rmse_g:.3f}px)")
            else:
                mode = (f"不受理(二峰だが合計占有率{f12:.3f}<{F12_MIN}, マッチRMSE中央値 "
                        f"第1={rmse_f:.3f}px 第2={rmse_g:.3f}px)")
        else:
            med_f = median_reproj_px(p3, p2, rvec_f, tvec_f, K, D)
            （以下、現在の med_f / med_g / diff を使う分岐をそのまま字下げして置く）
```

- `rest` の作り方は現在の `[all_samples[i] for i in range(n_pool) if i not in set(cluster.tolist())]` と同じ並び（`rest_idx` を経由するだけ）。`c2` は `rest` の中の添字なので、`rest_idx[i]` で `all_samples` の添字に戻す
- 等しい場合（`rmse_g == rmse_f`）は第1 クラスタ（`rmse_g < rmse_f` が偽）
- mode に「仲裁」を含むので、`main` の分類は現在のコードのまま「受理(仲裁)」になる
- 単峰高合意・非二峰の不受理・成立性不成立の判定は変えない

### 4.3 CLI・設定YAML・`main`（`phase4/refine_extrinsics.py`）

`build_arg_parser` の `--overwrite` の行の直後に追加する:

```python
    p.add_argument("--init-pose-from-toml", action="store_true",
                   help="入力TOMLの rotation / translation から精緻化を始める"
                        "（手動点PnPは行わず、前提条件もこの姿勢と比べる。二峰の仲裁は自動マッチ点で行い、手動点は記録と警告にだけ使う。feat-047）")
```

`CONFIG_CONVERTERS` に `"init_pose_from_toml": _yaml_bool,` を追加する（`"overwrite": _yaml_bool,` の直後）。`--config` の help の「フラグ（--overwrite）は」を「フラグ（--overwrite・--init-pose-from-toml）は」に変える（CLI から true 方向にだけ上書きできる点は `overwrite` と同じ）。`REQUIRED_OPTIONS` は変えない。

`main` の変更:

1. レポートのヘッダ: `report_lines.append(f"seed_base: {args.seed_base}")` の直後に、指定時だけ次の行を加える（指定なしではヘッダは現在と同じ）

   ```python
        if args.init_pose_from_toml:
            report_lines.append("初期姿勢: 入力TOMLの姿勢（--init-pose-from-toml）")
   ```

2. `process_camera(...)` の呼び出しに `init_pose_from_toml=args.init_pose_from_toml` を加える
3. カメラの分類: `status == "failed"` の場合は現在のコードが `f"失敗({stage})"` を作るので、`"失敗(入力TOMLの姿勢)"` になる（変更不要）

### 4.4 `estimate_intrinsics_loop.py`

1. import: `from refine_extrinsics import (...)` に `MANUAL_WARN_PREFIX` を加える
2. 最終精緻化のコマンド: `cmd` のリストの末尾（`"--overwrite"` の後）に `"--init-pose-from-toml"` を加える
3. 受理の確認（`if not refine_accepted(report_text, camera): ... return 4`）の直後、`# 評価` の前に追加する:

   ```python
    for line in report_text.splitlines():
        if line.startswith(MANUAL_WARN_PREFIX):
            rep.append(line)
            print(f"警告: {line}")
   ```

   - `report_text` は 1 カメラ（`--cameras {camera}`）分のレポートなので、camera の照合はしない
   - 手動点警告の有無で終了コード・評価の実行は変えない（FR-002 詳細 3）

### 4.5 境界条件

| 条件 | 動作 |
|---|---|
| 指定時、TOML の rotation が `[0.1, 0.2]`（要素数 2） | 当該カメラ「失敗(入力TOMLの姿勢)」、他カメラは続行 |
| 指定時、TOML の translation に `nan` / `inf` | 同上 |
| TOML の rotation / translation が数値に変換できない（文字列など）、またはキーが無い | `load_cameras_toml` の段階で例外になる（指定の有無によらず、本案件の前と同じ。範囲外） |
| 指定時、最終解の手動点再投影中央値がちょうど 8.0 px | 警告しない |
| 指定時、前提条件違反 | 現在と同じく「失敗(前提条件違反)」。手動点警告は出ない |
| 指定時、二峰（合計占有率 ≥ 0.9） | サンプルの RMSE の中央値が小さいクラスタを採用（§4.2.1）。手動点は使わない |
| 指定時、二峰で RMSE の中央値が等しい | 第1 クラスタを採用 |

### 4.6 インターフェース

- `refine_extrinsics.py`: CLI `--init-pose-from-toml`（フラグ）、設定キー `init_pose_from_toml`（`true` / `false`）。終了コードは変えない
- レポートの追加行（指定時だけ）: `初期姿勢: 入力TOMLの姿勢（--init-pose-from-toml）`、`手動点PnP: 実行しない（--init-pose-from-toml）`、`入力TOMLの姿勢: 不正（…）`、`手動点警告: 最終解の手動点再投影中央値=…px > 8.0px（…）`
- `estimate_intrinsics_loop.py`: CLI・設定キー・終了コードは変えない。ループのレポートに手動点警告の行が加わることがある

## 5. ログ・デバッグ設計

- 手動点警告は `refine_extrinsics.py` の標準出力（`  手動点警告: …`）、精緻化のレポート、ループのレポート、ループの標準出力（`警告: 手動点警告: …`）に出る
- 開始姿勢がどちらかは、精緻化のレポートの「初期姿勢:」「手動点PnP:」「チェーンA: 初期値=…」の行で確認できる

## 6. テスト設計

### 6.1 新規 `tests/test_feat047_refine_init_pose.py`

GPU・PLY を使わない。`refine_extrinsics.run_chain` を monkeypatch で置き換え、呼ばれたときの初期値（`rvec0`, `tvec0` 引数）を記録し、指定した姿勢の周りの 20 サンプル（`tests/test_feat026_refine.py` の `_make_pose` と同じ作り方、位置ノイズ 0.001 m・角度ノイズ 0.01°、seed 固定）を `{"accepted": True, "samples": [...], "diags": []}` として返す。`process_camera` を直接呼ぶ（`gaussians=None`、`tmp_dir=tmp_path`、`seed_base_cam=5000`）。

共通のデータ: K = [[1280,0,960],[0,1280,540],[0,0,1]]、D = 0、真の姿勢 P_true（カメラ中心 (0,0,0)、回転 0）、3D 点 8 点（奥行き 3〜6 m、画像全体に分布）を P_true で投影した 2D 点（`validated = {"p3":…, "p2":…, "names":[…], "image_path": tmp_path/"q.png"}`）。

| No | 内容 | 期待 |
|---|---|---|
| 1 | 指定あり。TOML の姿勢 = P_true から 10 cm ずらした姿勢、run_chain の返す収束先 = P_true | 3 本の run_chain の 1 本目（チェーン A）の初期値が TOML の姿勢と一致（`np.allclose`）。`pnp_manual` が呼ばれない（monkeypatch で呼ばれたら失敗する関数に置き換える）。status = accepted。レポートに「手動点PnP: 実行しない（--init-pose-from-toml）」と「チェーンA: 初期値=入力TOMLの姿勢(無摂動)」がある |
| 2 | 指定あり。`validated` の p3 は元の 3D 点のまま、p2 を「3D 点を x 方向に 1.0 m 平行移動してから P_true で投影した点」に置き換える（手動点 PnP の解は P_true から約 1.0 m 離れる）。TOML の姿勢 = P_true、収束先 = P_true | status = accepted（前提条件「満足」の行がある）。最終解の手動点再投影中央値 > 8.0 px なので、`MANUAL_WARN_PREFIX` で始まる行がレポートに 1 行あり、標準出力（capsys）にもある |
| 3 | 指定あり。No 1 と同じ（手動点は P_true と整合） | `MANUAL_WARN_PREFIX` で始まる行が無い |
| 4 | 指定あり。TOML の rotation が要素数 2、translation が `[nan, 0, 0]` の 2 ケース（parametrize） | status = failed、stage = "入力TOMLの姿勢"。run_chain が呼ばれない |
| 5 | 指定なし（引数を渡さない）。No 2 と同じデータ | `pnp_manual` の解がチェーン A の初期値（`np.allclose`）。前提条件の行が手動点 PnP の解と最終解の差で計算されている（違反 → status = failed、stage = "前提条件違反"）。レポートに「チェーンA: 初期値=手動点PnP解(無摂動)」があり、`MANUAL_WARN_PREFIX` の行・「初期姿勢:」の行が無い |
| 6 | 指定あり。TOML の姿勢 = P_true、収束先 = P_true から 60 cm ずらした姿勢 | status = failed、stage = "前提条件違反"。`MANUAL_WARN_PREFIX` の行が無い |
| 7 | `parse_args_with_config` に設定YAML `init_pose_from_toml: true`（必須項目もすべて書く）を渡す | `args.init_pose_from_toml is True`。設定YAMLに書かないと False |
| 8 | `estimate_intrinsics_loop.main`（`tests/test_feat041_intrinsics_loop.py` のテスト 28 と同じ準備: `_bug006_setup` 相当の monkeypatch、定数の `run_loop_iteration`、`evaluate_and_write` の置き換え）で、fake_run が書くレポートを `"手動点警告: 最終解の手動点再投影中央値=99.000px > 8.0px（…）\n  camA: 受理(単峰)\n"` にする | 終了コード 0。`{camera}_loop_report.txt` に手動点警告の行がある。標準出力に `警告: 手動点警告:` がある。評価（`evaluate_and_write`）が呼ばれている |
| 9 | No 8 で fake_run のレポートに手動点警告の行が無い | 終了コード 0。ループのレポート・標準出力に `手動点警告:` が無い |
| 10 | `decide_acceptance` を直接呼ぶ。チェーン 3 本 × 20 サンプルのうち 40 サンプルを姿勢 P1、20 サンプルを姿勢 P2（P1 から 30 cm 離す）の周り（冒頭の段落と同じノイズ: 位置 0.001 m・角度 0.01°、seed 固定）に置き、`diags` は各チェーン 21 個（`diags[0]` は `{"rmse": 1.0}`、j≥1 は P1 のサンプルに `{"rmse": 2.0}`、P2 のサンプルに `{"rmse": 1.0}`）。`arbitrate_by_matches=True` | accepted = True、最終解が P2 に近い（カメラ中心の差 < 5 mm）、mode に「第2峰採用」と「仲裁」がある |
| 11 | No 10 の RMSE を入れ替える（P1 に 1.0、P2 に 2.0） | accepted = True、最終解が P1 に近い、mode に「第1峰採用」 |
| 12 | No 10 で RMSE をすべて 1.5 にする | 第1 クラスタ（40 サンプルの P1）を採用 |
| 13 | No 10 のデータで、p2（手動点の 2D 座標）を 2 通り（P1 と整合、P2 と整合）にして呼ぶ | 2 回の戻り値の accepted・mode・最終解が一致する |
| 14 | No 10 のデータで `arbitrate_by_matches` を渡さない。p2 を P1 と整合させる | 現在と同じ仲裁（mode に「差=」があり、P1 を採用） |
| 15 | 合計占有率 < 0.9 になるデータ（P1 に 36、P2 に 14、残り 10 を互いに離れた位置に散らす）、`arbitrate_by_matches=True` | accepted = False、mode が「不受理(二峰だが合計占有率」で始まる |

No 8・9 の準備で必要な関数（`_bug006_setup` など）は、`tests/test_feat041_intrinsics_loop.py` から import する（同じ準備を書き写さない）。import できない構造の場合は、想定外として中断して報告する。

### 6.2 既存テストの変更

- `tests/test_feat042_config_yaml.py` の `test_16_subprocess_command_unchanged`: `expected` のリストの末尾（`"--overwrite"` の後）に `"--init-pose-from-toml"` を加える
- `tests/test_feat041_intrinsics_loop.py` の `test_28_relative_paths_from_other_cwd`: 末尾に `assert cmd[-1] == "--init-pose-from-toml"` を加える
- `tests/test_feat042_config_yaml.py` の 418 行目付近（`test_13a_refine_main` が使う準備）の差し替え用関数 `def process_camera(cam_name, cam_toml, validated, gaussians, tmp_dir, seed_base_cam, report_lines):` の引数の末尾に `init_pose_from_toml=False` を加える（本体は変えない）。§4.3 の `main` は `process_camera` を常に `init_pose_from_toml=` 付きで呼ぶため、旧シグネチャのままでは `TypeError` になる（実装時に判明。2026-12-04）
- `tests/test_feat042_config_yaml.py` の 380 行目付近の `EXPECTED_DEFAULTS["refine"]` に `"init_pose_from_toml": False` を加える（`test_12_backward_compat[refine]` は引数解析結果の辞書全体を比較するため、新しいフラグの既定値が無いと AssertionError になる。codex-05 で判明）

### 6.3 実行と保存

`uv run pytest -v` の全件を実行し、出力を `tests/results/feat-047_test_result.txt` に保存する。

### 6.4 実データでの確認（実装担当がステップ6で実行。GPU を使う）

既存のファイルは上書き・削除しない。出力先 `out_feat047` は存在しないこと（存在すれば中断して報告）。

```bash
# (a) morita（3D 基準点 CSV が PLY から約 1.4 m ずれたまま）
TORCH_CUDA_ARCH_LIST="9.0+PTX" uv run --project phase4 python phase4/estimate_intrinsics_loop.py \
  --config phase4/data/EIL/202612003-01/job.yaml \
  --out-dir phase4/data/EIL/202612003-01/out_feat047
echo "morita exit=$?"

# (b) 10F（3D 基準点 CSV が PLY と整合）
TORCH_CUDA_ARCH_LIST="9.0+PTX" uv run --project phase4 python phase4/estimate_intrinsics_loop.py \
  --config phase4/data/EIL/feat046-check/job.yaml \
  --out-dir phase4/data/EIL/feat046-check/out_feat047
echo "10F exit=$?"
```

確認すること（結果は `docs/issues/feat-047-refine-start-from-loop-pose/verification.md` に記録する。数値は各レポートからそのまま書き写す）:

1. (a) 精緻化のレポートに「初期姿勢: 入力TOMLの姿勢（--init-pose-from-toml）」「チェーンA: 初期値=入力TOMLの姿勢(無摂動)」がある。前提条件の行の差（cm / °）と判定、受理判定、手動点再投影中央値（初期解・最終解）、手動点警告の有無、終了コードを記録する
2. (a) 前提条件が「満足」で受理された場合は、手動点警告の行がループのレポートにあること。不受理・失敗の場合は想定外として、レポートの該当行を記録して報告する（再試行しない）
3. (b) 終了コード 0、手動点警告が無いこと、評価（`{camera}_eval.txt`）の判定と median・valid_ratio を記録する。比較のため、feat-046 の確認の出力（`phase4/data/EIL/feat046-check/` の `out/s25_20261124_152436_eval.txt`）の median・valid_ratio も並べて記録する（最終解は開始姿勢が変わるので一致しなくてよい）
4. (b) で終了コードが 0 でない、または手動点警告が出た場合は想定外として報告する

## 7. 設計判断（ADR 簡易版）

| 判断 | 理由 |
|---|---|
| `refine_extrinsics.py` にフラグを足す（既定は従来どおり手動点 PnP から始める） | feat-026 の単独の使い方（K 既知、入力 TOML の姿勢は信頼できない前提）を変えないため（NFR-001）。feat-041 から呼ぶときだけ付ける |
| 指定時は手動点 PnP を行わない | 開始姿勢にも前提条件にも使わない。手動点 PnP の失敗で、ループで得た姿勢の精緻化まで止めないため |
| 前提条件の比較相手を開始姿勢（入力 TOML の姿勢）にする | 50 cm / 10° は feat-026 M2 で「精緻化の開始点からのずれ」として測った収束域に由来する。比較の意味を M2 と揃える |
| 手動点と最終解の食い違いは警告だけ（受理・不受理に使わない） | ユーザー判断（2026-12-04）。手動点は精度が低い前提（基準点は雑に打つ運用）。ループと精緻化は 3DGS との自動マッチ点で姿勢を決めており、手動点のずれで正しい結果を捨てないため |
| 指定時の二峰の仲裁は自動マッチ点（サンプルの RMSE の中央値）で行う | ユーザー判断（2026-12-04）「手動点は精度が低い前提にしろ」「最終精緻化の入力に使っている点で」。サンプルの RMSE は、そのサンプルの姿勢で自動マッチ点（インライア）を再投影した誤差で、既に各反復の診断値として計算されている（追加のレンダ・マッチングが不要）。中央値にするのは、外れた反復 1 回に引きずられないため |
| RMSE の中央値の差に下限を設けない | 自動マッチ点による仲裁は実験で確かめておらず、差の大きさの意味を決める根拠が無い（未知の量を既知のように扱わない）。下限を設けると根拠のない値で受理・不受理が決まる。両方の値をレポートの受理形態の文字列に残し、後から確かめられるようにする |
| 警告のしきい値は 8.0 px（`PNP_MANUAL_REPROJ_PX` と同じ値） | 手動点 PnP がこの値を超える点を外れ値とみなすのと同じ基準。中央値で判定するので、半数以上の手動点が食い違うときに出る。実データで決めた値ではないので暫定とし、合否には使わない |
| 手動点警告は指定時だけ出す | 指定なしでは前提条件が手動点 PnP の姿勢と比べており、食い違いは前提条件違反として既に止まる。指定なしのレポートを変えない（NFR-001） |
| `main` は `process_camera` に常に `init_pose_from_toml=args.init_pose_from_toml` を渡す（既存テストの差し替え用関数の引数を足す） | 指定時だけ渡す分岐を作ると、呼び出しが 2 通りになり読みにくい。差し替え用関数はテストの中だけのもので、引数を足しても本体の動作は変わらない |
| ループ側は警告の行を先頭の文字列で検出する | 受理の判定（`refine_accepted`）と同じく、レポートの行で判定する既存の方式に合わせる。先頭の文字列は定数 `MANUAL_WARN_PREFIX` を共有して、2 つのファイルでずれないようにする |

## 8. 完了時の更新対象（ステップ8で Claude Code 本体が行う）

- `README.md`: `refine_extrinsics.py` の節に `--init-pose-from-toml`（設定キー `init_pose_from_toml`）の説明を追加する。`estimate_intrinsics_loop.py ほか` の節に、最終精緻化はループの結果の姿勢から始めること、手動点警告が出ることがあること（受理・不受理には使わない）を追加する
- feat-026 の requirements.md（FR-002・FR-005・FR-006）と feat-041 の requirements.md（FR-006）に、feat-047 の注記を追加する。FR-005 の注記には、`--init-pose-from-toml` 指定時は二峰の仲裁を自動マッチ点（各クラスタのサンプルの RMSE の中央値）で行い差の下限を設けないこと、指定なしでは従来の条件（全手動点の再投影誤差中央値の峰間差 ≥ 1.0 px）のままであることを書く
- `CLAUDE.md` のディレクトリ構成の `refine_extrinsics.py` と `estimate_intrinsics_loop.py` の説明に feat-047 を追記する
- `docs/BACKLOG.md`（Closed）、`docs/CHANGELOG.md`、本案件の README.md のステータス
