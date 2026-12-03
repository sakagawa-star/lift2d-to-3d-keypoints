# 機能設計書: feat-046 推定ウィザードを前半・後半の 2 本に分ける

前提: feat-045 の設計（`docs/issues/feat-045-estimate-wizard/design.md`）と実装（`phase4/estimate_wizard.py`、コミット 1c6838d）。本書は変更点だけを定める。記載の無い関数・文言・検査は現行の実装のまま変えない。

## 1. 対応要求マッピング

| 要求 | 設計 |
|---|---|
| FR-001 前半 | §4.2、§4.3 |
| FR-002 後半 | §4.2、§4.4 |
| FR-003 旧コマンドの扱い | §4.1、§4.5 |

## 2. システム構成

### 2.1 変更対象

| ファイル | 変更 |
|---|---|
| `phase4/estimate_wizard.py` | `_wizard`・`main` を `_step1`・`main1`・`_step2`・`main2` に分ける。`job_paths` に前半の記録を足す。`if __name__ == "__main__":` を削除し、モジュールにする |
| `phase4/estimate_wizard_step1.py` | 新規（前半の起動用。`main1` を呼ぶだけ） |
| `phase4/estimate_wizard_step2.py` | 新規（後半の起動用。`main2` を呼ぶだけ） |
| `tests/test_feat045_estimate_wizard.py` | `main` を通すテストを前半・後半に合わせて変える（§6.1） |
| `tests/test_feat046_estimate_wizard_split.py` | 新規（§6.2） |

既存の 3 ツールは変更しない。

## 3. 技術スタック

追加なし。

## 4. 詳細設計

### 4.1 起動用スクリプト

`phase4/estimate_wizard_step1.py`:

```python
"""feat-046: 推定ウィザードの前半（原本の検査 → 作業フォルダとカメラ名 → 範囲画像）。

実行方法（プロジェクトルートで）:
    uv run --project phase4 python phase4/estimate_wizard_step1.py
終了コード: 0=成功、1=ファイル操作の失敗・中断、2=引数エラー
設計根拠: docs/issues/feat-046-estimate-wizard-split/design.md
"""
import sys

from estimate_wizard import main1

if __name__ == "__main__":
    sys.exit(main1())
```

`phase4/estimate_wizard_step2.py` も同じ形で `main2` を呼ぶ（docstring は「後半（基準点の確認 → PLY → コピーと共用設定YAML → 書き出し・前処理・推定）」、実行方法は `TORCH_CUDA_ARCH_LIST="9.0+PTX" uv run --project phase4 python phase4/estimate_wizard_step2.py`、終了コードは feat-045 と同じ）。

`estimate_wizard.py` の docstring を「前半・後半が共通に使う関数の置き場。起動は estimate_wizard_step1.py / estimate_wizard_step2.py」に直し、末尾の `if __name__ == "__main__": sys.exit(main())` を削除する。

### 4.2 前半の記録と定数

- `job_paths` の戻り値に `"step1_record": job / "wizard_step1.yaml"` を足す（前半の記録）と `"step2_lock": job / ".wizard_step2.lock"`（後半の排他用。§4.4 手順 3b）
- 前半の記録の中身（`format_step1_record(camera: str, original: Path) -> str`）:

  ```
  # 推定ウィザード前半の記録（estimate_wizard_step1.py が作成。estimate_wizard_step2.py が読む。feat-046）
  camera: {camera}
  original: {original}
  ```

  `original` は原本のコピーの絶対パス（`p["original"]`）
- 前半の記録の読み込み（`load_step1_record(path: Path) -> tuple[str, Path]`）: `load_yaml_flat(str(path))` で読み、キーが `camera`・`original` の 2 つちょうどで、`camera_name_error(camera) is None`、`Path(original) == path.parent.resolve() / ("original" + Path(original).suffix)`（作業フォルダの所定の原本コピーを指している。別の画像を指すように書き換えられていると、確認に使う画像と `job.yaml` の画像が食い違うため。codex-04）、`Path(original).is_file()` であれば `(camera, Path(original))` を返す。それ以外（ファイルが無い・読めない〔`OSError`・`UnicodeDecodeError`〕・キーの過不足・規則違反・原本のコピーが無い）は `ValueError(理由)` を送出する
- 定数 `STEP2_COMMAND = 'TORCH_CUDA_ARCH_LIST="9.0+PTX" ' + shlex.join(["uv", "run", "--project", str(PHASE4_DIR), "python", str(PHASE4_DIR / "estimate_wizard_step2.py")])`（表示用）

### 4.3 前半（`_step1(input_fn, state) -> int`、`main1(argv=None, input_fn=input) -> int`）

`_step1` は現行 `_wizard` の手順 1〜4（原本、作業フォルダ、カメラ名、範囲画像）をそのまま行い、続けて:

1. 範囲画像と 2D 点 CSV の書式の表示（現行の手順 4 の表示）のうち、最後の行「2D 点 CSV ができたら、そのパスを入力してください。」は表示しない
2. `p["step1_record"].write_text(format_step1_record(camera, p["original"]), encoding="utf-8")`、`state["step1_done"] = True`
3. 次を表示して 0 を返す:

   ```
   前半が終わりました。
   範囲画像を見ながら原本に 2D 点を打ち、2D 点 CSV（上の書式）を作ってください。3D 基準点 CSV と 3DGS の PLY も用意してください。
   用意ができたら、次のコマンドで後半を実行してください（作業フォルダの名前 {name} を答えます）:
   {STEP2_COMMAND}
   ```

`main1` は現行 `main` と同じ形（`argparse`〔description は前半の説明、`allow_abbrev=False`〕、`try` で `_step1` を呼ぶ）。`KeyboardInterrupt`・`EOFError` では「中断しました。」を表示し、`"job" in state` かつ `not state.get("step1_done")` なら「作業フォルダ: {job}（そのまま残しています）」と「この作業フォルダは後半で使えません。新しい作業フォルダ名で前半をやり直してください。」を表示して 1 を返す。`OSError` は現行と同じ。

### 4.4 後半（`_step2(input_fn, state) -> int`、`main2(argv=None, input_fn=input) -> int`）

`_step2`:

1. 次を表示する:

   ```
   推定ウィザードの後半です。前半（estimate_wizard_step1.py）で作った作業フォルダの名前を答えてください（作業フォルダは {JOBS_DIR} の下にあります）。
   ```

2. ループで `name = ask(input_fn, "作業フォルダの名前")`。次のとき理由を表示して聞き直す:
   - `JOB_NAME_RE.fullmatch(name)` でない →「エラー: 作業フォルダの名前は英数字・_・- だけで書いてください: {name}」
   - `not (JOBS_DIR / name).is_dir()` →「エラー: その名前の作業フォルダがありません: {JOBS_DIR / name}」
   - `load_step1_record(JOBS_DIR / name / "wizard_step1.yaml")` が `ValueError` →「エラー: 前半が最後まで済んでいない作業フォルダです（{理由}）。前半からやり直してください」
3. `job = (JOBS_DIR / name).resolve()`、`state["job"] = job`。`job_place_error(job)` が文言を返したら表示して 1 を返す。`camera, original = load_step1_record(...)`（2 で読んだ値）。`p = job_paths(job, original.suffix)`
3b. **排他**: `lock = open(p["step2_lock"], "a")`（`p["step2_lock"]` は `job / ".wizard_step2.lock"`。`job_paths` に足す）、`fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)`。`BlockingIOError`（`OSError` の一種）なら「エラー: この作業フォルダの後半は別のプロセスで実行中です: {job}」を表示して 1 を返す。取得できたら `state["lock"] = lock` に持ち、`main2` の終了時（`finally`）に閉じる（プロセスが終了すればロックは OS が解放するので、切断後の再実行は妨げない）。子プロセス（3 ツール）には引き継がれない（`subprocess.run` の既定 `close_fds=True`）
4. `p["job_yaml"]` が存在する（`os.path.lexists`）なら、次を表示して 1 を返す（3 ツールのどこまで済んだかは判定しない）:

   ```
   この作業フォルダは後半の入力が済んでいます（共用設定YAML: {p["job_yaml"]}）。
   3 ツールはウィザードの外で実行してください。手で実行する場合のコマンド:
   {manual_commands の 3 行}
   既に実行した工程の出力がある場合は、各ツールのエラーメッセージと README（estimate_intrinsics_loop.py ほかの節）の続け方に従ってください。
   ```
5. `img = cv2.imread(str(original), cv2.IMREAD_COLOR | cv2.IMREAD_IGNORE_ORIENTATION)`。`None` なら `OSError("原本のコピーを読めません: …")`。`h, w = img.shape[:2]`、`y0, crop_h = compute_crop(w, h)`、`rng = valid_range(w, h, y0)`。「カメラ名: {camera}、打てる範囲 x={x_min}〜{x_max}、y={y_min}〜{y_max}」を表示
6. 以降は現行 `_wizard` の手順 5〜8（基準点の確認、PLY、コピーと共用設定YAML、実行）をそのまま行う（`state["yaml_done"]`・`state["running"]` の設定も現行どおり）

#### 4.4.1 共用設定YAMLの書き込み

現行の `p["job_yaml"].write_text(...)` を、同じフォルダの一時ファイルに書いてから公開する形に変える: `tmp = p["job_yaml"].with_name(".job.yaml.tmp")` に `write_text` → `os.replace(tmp, p["job_yaml"])`。途中で中断した場合は一時ファイルだけが残り（次の後半の実行で上書きされる）、`job.yaml` は存在しない。

#### 4.4.2 `main2`

`main2` は現行 `main` と同じ形。ただし中断時の分岐は `state["yaml_done"]` ではなく、作業フォルダが決まっていれば（`"job" in state`）`job_yaml = state["job"] / "job.yaml"` を `main2` の中で求め、`os.path.lexists(job_yaml)`（`job.yaml` が公開済みか）で判定する。公開済みで `not state.get("running")` なら「次のコマンドで続けられます:」と `manual_commands(job_yaml)` の 3 行を表示する（`state["job_yaml"]` は使わない。公開直後の中断ではまだ設定されていないため）。ロック（`state["lock"]`）はこの表示が終わるまで閉じない（`finally` で閉じる）（`os.replace` の直後、`yaml_done` を立てる前に中断した場合も、公開済みとして手動の 3 コマンドを表示するため。codex-04）。公開前の場合の文言は、現行 `main` の `not state.get("yaml_done")` の場合の文言を「同じ作業フォルダ名（{job.name}）で後半をもう一度実行すれば、基準点の確認から続けられます。」に置き換える（`"job" in state` の場合だけ。作業フォルダ名を答える前の中断では何も足さない）。`yaml_done` かつ `not running` の場合と `OSError` は現行どおり。

後半の再実行で、前回の後半が途中まで書いたファイル（`points_check.png`・`points_2d_original.csv`・`points_3d.csv`・`point_cloud.ply`）は、現行の書き込み（`cv2.imwrite`・`shutil.copyfile`）で上書きされる（共用設定YAMLが無い限り、これらは後半だけが書くファイル）。

### 4.5 削除

- 現行 `_wizard`・`main` は削除する（`_step1`・`_step2` に分けた中身に置き換え）
- 手順 1〜8 の共通部分は、重複を避けるため内部関数に切り出してよい（`_ask_original`、`_ask_new_job`、`_ask_camera`、`_write_crop_area`、`_confirm_points`、`_ask_ply`、`_copy_and_write_yaml`、`_run_confirm` など。名前は実装に任せる）。ただし表示文言・検査の順序・聞き直しの挙動は現行と同じにする

### 4.6 境界条件

| 条件 | 動き |
|---|---|
| 前半の記録が無い作業フォルダ（前半を中断したもの） | 後半で「前半が最後まで済んでいない」と表示して聞き直す |
| 後半を途中で中断し、同じ名前で後半を再実行 | 基準点の確認から最初に戻って進む。前回のコピー等は上書き |
| 共用設定YAMLまで済んだ作業フォルダで後半を実行 | 入力済みである旨と手で実行する 3 コマンドを表示して終了コード 1（どこまで済んだかは判定しない） |
| 同じ作業フォルダで後半を 2 つ同時に起動 | 後から起動したほうが「別のプロセスで実行中」で終了コード 1 |
| 前半の記録を人が書き換えた（規則違反のカメラ名、原本のコピーの削除など） | 後半で「前半が最後まで済んでいない作業フォルダです（理由）」と表示して聞き直す |

## 5. ログ・デバッグ設計

feat-045 と同じ。

## 6. テスト設計

`tests/test_feat045_estimate_wizard.py` の補助関数（`_inputs`・`_patch_exif`・`_make_files`・`_jobs`）は、新規テストから import して使ってよい。

### 6.1 既存テスト（`tests/test_feat045_estimate_wizard.py`）の変更

`ew.main` を呼ぶテストは、前半 `ew.main1` と後半 `ew.main2` に分けて呼ぶ形に変える。補助関数を次のように変える:

- `_answers1(src, name)` → `[str(src), name, "cam"]`（前半の答え）
- `_answers2(name, c2, c3, ply, last="n")` → `[name, str(c2), str(c3), "y", str(ply), last]`（後半の答え）
- 前半・後半を続けて行う補助 `_run_both(...)`: `ew.main1([], input_fn=_inputs(_answers1(...)))` が 0 であることを確かめてから `ew.main2([], input_fn=_inputs(answers2))` の戻り値を返す

テストごとの変更（期待値は現行と同じ。呼び方だけ変える）:

| No | 変更 |
|---|---|
| 14・15・17・17b・18・24・28・29b・31・34 | `_run_both` で前半 → 後半。No.28 の「カメラ名の説明」「作業フォルダの説明」は前半の出力、「3DGS の PLY ファイルのパス」は後半の出力で確かめる。No.29b は前半で止まる（戻り値 1、作業フォルダが作られない） |
| 16・25・27 | 前半だけ（`ew.main1`）。最後に前半の戻り値 0 と前半の記録の存在を確かめる（後半は呼ばない） |
| 19・33 | 前半の途中（作業フォルダ作成後、カメラ名の後〔範囲画像の前〕）で `EOFError`。戻り値 1、「新しい作業フォルダ名で前半をやり直してください」が表示される（No.33 の期待文言をこれに変える） |
| 20 | `ew.main1(["--foo"])` と `ew.main2(["--foo"])` の両方で `SystemExit` の code が 2 |

No.19 で `EOFError` を起こす位置について: 前半の答えは原本・作業フォルダ名・カメラ名の 3 つで、カメラ名の後は質問が無い。そのため `_write_image` を `monkeypatch` で `KeyboardInterrupt` を送出するものに差し替えて、作業フォルダ作成後・範囲画像の書き込み時に中断させる。

### 6.2 新規 `tests/test_feat046_estimate_wizard_split.py`

| No | 対象 | 内容 | 期待 |
|---|---|---|---|
| 1 | 前半だけ | 答えは `_answers1(src, "job1")` | 戻り値 0。作業フォルダに `original.png`・`crop_area.png`・`wizard_step1.yaml` だけがある。`wizard_step1.yaml` を `load_yaml_flat` で読むと `camera: cam`、`original` が `original.png` の絶対パス。標準出力に「前半が終わりました」、`estimate_wizard_step2.py`、作業フォルダ名 `job1` がある。「2D 点 CSV ができたら、そのパスを入力してください」は無い |
| 2 | 前半 → 後半 | `_run_both`（最後は `n`。実行しない） | 後半の戻り値 0。作業フォルダの中身が feat-045 No.14 と同じ 7 ファイル＋`wizard_step1.yaml`＋`.wizard_step2.lock`（`.job.yaml.tmp` は無い） |
| 3 | 後半の作業フォルダ名の聞き直し | 前半を `job1` で済ませ、`JOBS_DIR / "half"`（前半の記録なし）を作っておく。後半の答え: `a/b`・`none`（無い）・`half`・`job1`、以下 `_answers2` と同じ | 最初の 3 つでそれぞれの理由（「英数字」「ありません」「前半が最後まで済んでいない」）を表示して聞き直し、戻り値 0 |
| 4 | 後半の中断と再実行 | 前半の後、後半を「2D・3D・`y`」まで答えたところで `EOFError`（PLY の前） → 戻り値 1、「同じ作業フォルダ名（job1）で後半をもう一度実行すれば」が表示。続けて同じ名前で後半を最後まで（`n`）| 2 回目の戻り値 0 |
| 5 | 共用設定YAMLが既にある | 前半 → 後半（`n`）の後、もう一度後半を `job1` で実行 | 戻り値 1。「後半の入力が済んでいます」と `manual_commands` の 3 行。基準点の質問はされない（答えは名前だけで足りる） |
| 10 | 排他 | 前半の後、テスト側で `job1/.wizard_step2.lock` を開いて `fcntl.flock(LOCK_EX)` したまま後半を `job1` で実行 | 戻り値 1、「別のプロセスで実行中」。ロックを閉じた後に後半を実行すると進める |
| 11b | 公開直後の中断 | 前半の後、`os.replace` を「本物の `os.replace` を呼んだ後に `KeyboardInterrupt` を送出する」ものに差し替えて後半を最後まで答える | 戻り値 1。`job.yaml` があり、「もう一度実行すれば」ではなく手動の 3 コマンドが表示される |
| 6b | 前半の記録が別の画像を指す | `wizard_step1.yaml` の `original` を作業フォルダ外の既存画像の絶対パスに書き換えて後半を実行（2 回目の答えで正しい作業フォルダ名） | 「前半が最後まで済んでいない作業フォルダです」（理由に原本のコピー）を表示して聞き直す |
| 11 | 共用設定YAMLの書き込み途中の中断 | 前半の後、`os.replace` を `KeyboardInterrupt` を送出するものに `monkeypatch` して後半を最後まで答える → 戻り値 1、`job.yaml` が無い。`monkeypatch` を戻して同じ名前で後半を実行 | 2 回目は基準点の確認から進み、戻り値 0（`n`） |
| 6 | `load_step1_record` | (a) 正常、(b) キー不足、(c) 余分なキー、(d) カメラ名 `cam 1`、(e) 原本のコピーが無い、(f) ファイルが無い | (a) は (camera, Path)、(b)〜(f) は `ValueError` |
| 7 | `format_step1_record` | camera `cam`、original `/x/original.jpg` | §4.2 の 3 行 |
| 8 | 旧コマンド | `estimate_wizard.py` を `subprocess.run([sys.executable, PHASE4_DIR / "estimate_wizard.py"], input="", capture_output=True, text=True)` で実行 | 終了コード 0 で、標準出力が空（対話を始めない） |
| 9 | 起動用スクリプト | `estimate_wizard_step1.py --help`・`estimate_wizard_step2.py --help` を subprocess で実行 | どちらも終了コード 0 |

### 6.3 実行と保存

`uv run pytest -v` の全件を実行し、出力を `tests/results/feat-046_test_result.txt` に保存する。

### 6.4 実データでの確認（実装担当がステップ6で実行。GPU を使う）

プロジェクトルートで、前半と後半に答えを標準入力から流す。作業フォルダ名は `feat046-check`（`phase4/data/EIL/feat046-check` は存在しないこと。既存のファイルは上書き・削除しない）。

```bash
printf '%s\n' \
  phase4/data/10F/s25_original/20261124_152436.jpg \
  feat046-check \
  s25_20261124_152436 \
| uv run --project phase4 python phase4/estimate_wizard_step1.py
echo "step1 exit=$?"

printf '%s\n' \
  feat046-check \
  phase0/data/points_2d_10F.csv \
  phase0/data/kijunten_locations_10F.csv \
  y \
  phase4/data/10F/point_cloud.ply \
  y \
| TORCH_CUDA_ARCH_LIST="9.0+PTX" uv run --project phase4 python phase4/estimate_wizard_step2.py
echo "step2 exit=$?"
```

確認すること（結果は `docs/issues/feat-046-estimate-wizard-split/verification.md` に記録する）:

1. 前半・後半とも終了コード 0。前半の出力に後半の起動コマンドと作業フォルダ名がある
2. feat-045 design.md §6.3 の確認 2〜4 と同じ `cmp`（作業フォルダは `phase4/data/EIL/feat046-check`。比較元はまず feat-045 design.md §6.3 の SHA-256 表で照合し、一致すればそのまま使う。一致しなければ中断して報告）
3. もう一度後半を `feat046-check` で実行すると（答えは名前だけ）、「後半の入力が済んでいます」と手動実行のコマンドを表示して終了コード 1

手順 2 が一致しない場合は想定外として中断し報告する。

## 7. 設計判断（ADR 簡易版）

| 判断 | 理由 |
|---|---|
| 2 本に分ける（1 本のまま途中から再開する案は採らない） | ユーザー判断。待ち時間中にプロセスが動いていないので、通信が切れても失うものがない。再開の判定が「前半の記録の有無」と「共用設定YAMLの有無」の 2 つで済む |
| 前半の記録をファイルで残す | 後半は作業フォルダ名だけを聞く。カメラ名と原本のコピーの場所を前半から引き継ぐ必要がある。前半の記録を最後に書くことで「前半が最後まで済んだ」の印にもなる |
| 後半は Exif の検査をし直さない | 前半で検査済みの原本のコピーを使う。打てる範囲は画像の大きさだけで決まるので求め直す |
| 後半は作業フォルダ単位で排他する（`fcntl.flock`） | 通信が切れた後に再接続して後半を起動したとき、先のプロセスが残っていると同じ固定パスに入力をコピーし合う（codex-01）。プロセス終了で OS が解放するので、切断後の再実行は妨げない。実行環境は Linux（WSL2 の Ubuntu）なので `fcntl` が使える。後半の親プロセスだけが終了して 3 ツールの子プロセスが残る場合（実行中の切断）は、下の判断により対象外 |
| 3 ツールの実行中の切断は対象外（どこまで済んだかの自動判定をしない） | codex-01・02 で「実行中に切れた後の続きの案内」の系統の指摘が 2 回続いた（推定の完了判定、復旧先 out_N、残った子プロセスとの競合）。行き詰まり検出（CLAUDE.md）に従い取り下げ、ユーザー判断（2026-11-26）で対象外とした。本案件の目的は点打ち中の切断への対策。実行中の切断には tmux などの運用で備える |
| 共用設定YAMLは一時ファイルに書いてから公開する | 後半の入力が済んだかを共用設定YAMLの有無で判定するため、書き込み途中の不完全なファイルを残さない（codex-01） |
| 共用設定YAMLがある作業フォルダでは後半を受け付けない | 後半の入力は共用設定YAMLの作成で完了する。以降は 3 ツールの出力があり得るので、入力のやり直しで上書きしない。続きは feat-045 の手動コマンドで行う |
| `estimate_wizard.py` はモジュールにし、通しの 1 本は残さない | 2 本に分けた目的（待ち時間中にプロセスを残さない）と、同じことをする入口が 2 つある状態を避けるため |

## 8. 完了時の更新対象（ステップ8で Claude Code 本体が行う）

- `README.md`: スクリプト一覧の `estimate_wizard.py` の行を `estimate_wizard_step1.py`・`estimate_wizard_step2.py` の 2 行に置き換える。`estimate_intrinsics_loop.py ほか` の節の推定ウィザードの説明を、前半・後半の 2 コマンドに書き換える（起動コマンド、どこまでが前半か、後半で作業フォルダ名を答えること、中断したときの続け方、作業フォルダの構成に `wizard_step1.yaml` を足す。後半の 3 ツールの実行中に通信が切れる心配がある場合は tmux などの中で後半を実行すること、後半の入力が済んだ作業フォルダで後半を起動すると手動のコマンドを表示して終わること）
- `CLAUDE.md`: ディレクトリ構成の `estimate_wizard.py` の説明を「前半・後半が共通に使う関数」に変え、`estimate_wizard_step1.py`・`estimate_wizard_step2.py` の行を足す
- feat-045 の文書: `docs/issues/feat-045-estimate-wizard/README.md` の冒頭（ステータスの後）に「注記（feat-046、{完了日}）: ウィザードは前半 `estimate_wizard_step1.py`・後半 `estimate_wizard_step2.py` の 2 本に分けられた。`estimate_wizard.py` は単独では起動しない。現在の使い方は README と `docs/issues/feat-046-estimate-wizard-split/` を参照」を足す
- `docs/BACKLOG.md`（Closed）、`docs/CHANGELOG.md`、本案件 README のステータス
