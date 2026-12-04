# CHANGELOG

## リリース履歴

### 2026-12-04

- **bug-009**: 推定ループの最初の手動点 PnP が、K 既知用の許容幅 8 px で失敗する不具合の修正
  - 原因: `estimate_intrinsics_loop.py` は開始姿勢を `refine_extrinsics.pnp_manual`（RANSAC の再投影しきい値 8 px）で求めていた。8 px は K 既知の feat-026 の値で、初期 TOML の K は Exif からの概算のため、焦点距離が約 8 % ずれると正しく対応した手動点でも RANSAC が失敗し、終了コード 1 になっていた（morita の 6 点、f = 1171.2 で再現）
  - 修正: 新しい関数 `pnp_all_points` で、外れ値を除かず全手動点で解く（ユーザー決定）。SQPnP で初期値を求め、ITERATIVE で再投影誤差を最小化する（初期値なしの ITERATIVE は 6 点の DLT が点の誤差で破綻するため。合成データで 1 点 20 px のずれに対し DLT 12.7 m、SQPnP 0.19 m）。ループのレポートは「inlier=N」→「全点使用（外れ値除去なし）」。`refine_extrinsics.py` の単独利用（8 px）は変更しない
  - 文書: feat-041 requirements.md（FR-002 に注記）・design.md（§4.2.2、§8 テスト 19。あわせて §4.2.6 に feat-047 の `--init-pose-from-toml` の反映漏れを訂正）、README の `estimate_intrinsics_loop.py ほか` の節、CLAUDE.md のディレクトリ構成
  - テスト: `tests/test_bug009_loop_initial_pnp.py` 新規 9 件、既存テストの差し替え 3 か所、全体 858 passed / 1 skipped（`tests/results/bug-009_test_result.txt`）。実データで morita（そのまま・f = 1171.2）と 10F がいずれも終了コード 0・評価合格（`docs/issues/bug-009-loop-initial-pnp-tolerance/verification.md`）。Codex レビュー codex-01〜03。実装は Sonnet サブエージェント委任。手動テスト合格（2026-12-04、f = 1171.2 で評価合格 median 0.410px）

- **feat-047**: 最終精緻化をループ結果の姿勢から始める
  - 背景: `refine_extrinsics.py` は入力 TOML から K と歪み係数だけを使い、姿勢を捨てて手動点 PnP から精緻化を始め直していた。前提条件（開始点と最終解の差 ≤ 50 cm / 10°）もその姿勢と比べていたため、morita のシーン（3D 基準点 CSV が PLY から約 1.4 m ずれていた）では、ループが収束し 3 チェーンが同じ姿勢に合意しても「前提条件 143.65cm 違反」で終了コード 4 になった。feat-041 の要求 FR-006 が開始点を決めていなかったため feat として扱った（ユーザー判断）
  - `refine_extrinsics.py` に `--init-pose-from-toml`（設定キー `init_pose_from_toml`）を追加。指定時は手動点 PnP を行わず入力 TOML の姿勢から始め、前提条件もこの姿勢と比べる。手動点は精度が低い前提で扱い（ユーザー判断）、二峰の仲裁は自動マッチ点（各クラスタのサンプルの RMSE の中央値。峰間差の下限なし）で行う。最終解の手動点再投影中央値が 8.0 px を超えると「手動点警告:」をレポートに出す（受理・不受理には使わない）。姿勢が要素数 3 でない・nan/inf を含むカメラは当該カメラだけ失敗。指定しなければ従来どおり
  - `estimate_intrinsics_loop.py` は `--init-pose-from-toml` を付けて呼び、手動点警告をループのレポートと画面に写す
  - 文書: README の `refine_extrinsics.py` と `estimate_intrinsics_loop.py ほか` の節、feat-026 requirements.md（FR-002・FR-005・FR-006）と feat-041 requirements.md（FR-006）に注記、CLAUDE.md のディレクトリ構成
  - テスト: `tests/test_feat047_refine_init_pose.py` 新規 17 件、`tests/test_feat041_intrinsics_loop.py`・`tests/test_feat042_config_yaml.py` を追従、全体 849 passed / 1 skipped（`tests/results/feat-047_test_result.txt`）。実データで morita（受理、評価合格 median 0.401px、手動点警告 159.3px）と 10F（受理、警告なし、評価合格 median 0.688px）を確認（`docs/issues/feat-047-refine-start-from-loop-pose/verification.md`）。Codex レビュー codex-01〜06（実装中に既存テストの差し替え用関数・既定値の一覧の設計漏れが判明し、設計を直して再レビュー）。実装は Sonnet サブエージェント委任。手動テスト合格（2026-12-04、morita で終了コード 0、前提条件 0.01cm/0.001° で満足）

- **bug-008**: スマートフォン静止画の前処理で、4:3 以外の縦横比（16:9）の原本の初期焦点距離を誤る不具合の修正
  - 原因: `prepare_phone_photo.py` の初期焦点距離が、35mm 換算焦点距離を原本自身の対角を基準に画素へ換算していた。35mm 換算値はセンサー全体（4:3）の対角が基準（Galaxy S25 は 4:3・16:9 とも同じ値 23 を記録）のため、16:9 の原本では焦点距離が小さく出て、手動点 PnP が失敗していた
  - 修正: `initial_focal_px` の基準を 4:3 の画面の対角（幅 `max(W, H×4/3)` の 5/4）に変更。4:3 の原本の結果は変わらない。対象は手元に原本のある 4:3・16:9（フル・1:1 は対象外。ユーザー指示）
  - 文書: feat-041 requirements.md（FR-001 に注記）・design.md（§4.1 の式）、README の写真情報ファイルの説明に `focal_length_35mm` はセンサー全体（4:3）基準の値であることを追記
  - テスト: `tests/test_bug008_aspect_focal.py` 新規 4 件、全体 833 passed / 1 skipped（`tests/results/bug-008_test_result.txt`）。Codex レビュー codex-01〜03。実装は Sonnet サブエージェント委任。手動テスト合格（2026-12-04、16:9 の原本で f=1275.71、手動点 PnP inlier 5/5。その後の最終精緻化の不受理は基準点 CSV のずれによるもので本案件の範囲外）

### 2026-11-26

- **feat-046**: 推定ウィザードを前半・後半の 2 本に分割
  - 理由（ユーザー）: 範囲画像を見てから 2D・3D 基準点を用意するまでに時間がかかり、その間に通信が切れるとウィザードが終わって作業フォルダを作り直す必要があった
  - 前半 `phase4/estimate_wizard_step1.py`: 原本検査 → 作業フォルダ名とカメラ名 → 範囲画像 → 前半の記録 `wizard_step1.yaml`（カメラ名と原本のコピー）を最後に書いて終了し、後半の起動コマンドと作業フォルダ名を表示。後半 `phase4/estimate_wizard_step2.py`: 作業フォルダ名だけを聞き、前半の記録を読んで基準点の確認 → PLY → コピーと `job.yaml` → 書き出し・前処理・推定。`estimate_wizard.py` は共通の関数の置き場（単独では起動しない）
  - 後半は作業フォルダ単位で排他（`fcntl.flock`）。`job.yaml` は一時ファイルに書いてから `os.replace` で公開し、`job.yaml` の有無で後半の入力が済んだかを判定（無ければ同じ名前で後半を再実行して基準点の確認から続けられる。あれば手動の 3 コマンドを表示して終了コード 1）。前半の記録の `original` が作業フォルダ内の原本コピーを指さなければ受け付けない
  - 3 ツールの実行中の通信切断は対象外（どこまで済んだかの自動判定はしない。tmux などの運用で備える）。Codex で同じ系統の指摘が 2 回続いたため取り下げ、ユーザー判断で決定
  - テスト: `tests/test_feat046_estimate_wizard_split.py` 新規、`tests/test_feat045_estimate_wizard.py` を前半・後半の呼び出しに変更、全体 829 passed / 1 skipped（`tests/results/feat-046_test_result.txt`）。実データで前半 → 後半を通し、推定結果が feat-044 とバイト一致（`docs/issues/feat-046-estimate-wizard-split/verification.md`）。Codex レビュー codex-01〜06。実装は Sonnet サブエージェント委任。手動テスト合格（2026-11-26）
  - 文書: README のスクリプト一覧とウィザードの説明、CLAUDE.md のディレクトリ構成、feat-045 README に注記

- **feat-045**: スマートフォン静止画のカメラパラメータ推定ウィザード `phase4/estimate_wizard.py`（対話式 CLI）
  - 目的（ユーザー要求）: 設定YAMLを書き、ファイル名・ディレクトリ名を決め、入力を置き場所にコピーする手間を減らす。既存の 3 ツール（書き出し・前処理・推定）は変更せず、子プロセスとして順に実行する
  - 流れ: 原本の検査（書き出し・前処理と同じ判定を点打ちの前に行う。Exif の無い画像は対象外）→ 作業フォルダ名（`phase4/data/EIL/{名前}/` に作る）とカメラ名（英数字・`_`・`-`、先頭 `-` と `metadata` は不可）→ 2D 点を打てる範囲の画像（前処理の座標変換・範囲判定と同じ計算。4000x3000 で x=1〜3998、y=376〜2623）→ 人が GIMP で 2D 点を打つ → 2D・3D 基準点の名前照合（2D にだけある名前・重複・`,` `"` 改行を含む名前・範囲内 6 点未満・UTF-8 でない CSV は聞き直し）と確認画像（`phase0/visualize_points_2d.py` と同じ描き方）→ 入力のコピーと共用設定YAML（絶対パス）→ 書き出し → 前処理 → 推定。失敗・中断時は続きのコマンド（前処理に `--overwrite`、推定に新しい `--out-dir`）を表示
  - 手動テストでの指摘（イテレーション1）: 作業フォルダをパスで聞き、説明も無かったため、名前だけでリポジトリ直下に作られた。名前だけを受け付けて `phase4/data/EIL/` の下に作る形に変更し、作業フォルダ・カメラ名の質問の前に説明を表示するようにした。`phase4/data`・`phase4/data/EIL` のシンボリックリンクの検査は、Codex で同じ系統の指摘が続いたためユーザー判断で対象外とした
  - テスト: `tests/test_feat045_estimate_wizard.py` 新規 38 件、全体 814 passed / 1 skipped（`tests/results/feat-045_test_result.txt`）。実データ確認で、ウィザード経由の前処理出力・推定結果（loop.toml・final.toml）が feat-044 の手動実行とバイト一致（`docs/issues/feat-045-estimate-wizard/verification.md`）。Codex レビュー codex-01〜12（初版 01〜06、イテレーション1 07〜12）。実装は Sonnet サブエージェント委任。手動テスト合格（2026-11-26）
  - 文書: README のスクリプト一覧と `estimate_intrinsics_loop.py ほか` の節、CLAUDE.md のディレクトリ構成を更新

- **feat-044**: 前処理の Exif 依存の整理（写真情報ファイルの分離、`--expect-model` / `--expect-focal-mm` の削除）
  - 新スクリプト `phase4/extract_photo_info.py`: 原本の Exif の 35mm 換算焦点距離（`FocalLengthIn35mmFilm`）を写真情報ファイル（フラット `key: value`、項目は `focal_length_35mm` の 1 つ）に書き出す。上書きしない（`--overwrite` は無く、出力先が既に存在すれば終了コード 1。案内は「別の出力パスを指定してください」で削除は勧めない）。一時ファイルに全体を書いてから `os.link` で公開し、不完全なファイルを残さない。Exif に値が無ければ手で書くときの書式を表示して終了コード 1。`--config` で前処理・推定と 1 つの YAML を共用できる
  - `prepare_phone_photo.py`: 必須の `--photo-info`（キー `photo_info`）を追加し、初期焦点距離の 35mm 換算焦点距離を写真情報ファイルから読む（Exif の焦点距離タグは参照しない）。Exif の無い画像でも写真情報ファイルを手で書けば使える。写真情報ファイルは未知のキーを拒否し、値は 0 より大きい有限の数値（小数可）。写真情報ファイルが前処理の出力・その一時ファイルと同じファイルを指す場合は処理開始前に終了コード 1。`Orientation`・`DigitalZoomRatio` の検査は Exif に値がある場合だけ行う
  - 削除: `--expect-model`・`--expect-focal-mm`（キー `expect_model`・`expect_focal_mm`）と `Model`・`FocalLength` の検査。設定YAMLに残っていると 3 ツールとも終了コード 2。理由はユーザー判断「設定YAMLは人が手で書く。Exif の値を見て書き写す項目は間違うので作らない」。Exif の値を YAML ではなく別ファイルに分けたのは「Exif が無い画像でもツールを使えるように」（ユーザー判断）
  - `estimate_intrinsics_loop.py`: 共用 YAML で無視するキーを `image` `photo_info` `points_2d_original` `overwrite` に更新
  - テスト: `tests/test_feat044_photo_info.py` 新規 18 件、feat-041 テスト 4・7d の変更とテスト 29 の追加、feat-043 テストの変更とテスト 19 の追加、全体 776 passed / 1 skipped（`tests/results/feat-044_test_result.txt`）。実データ確認（GPU なし）で前処理の出力 3 ファイルが feat-043 とバイト一致、Exif を除いた JPEG と手書きの写真情報ファイルで前処理が完走（`docs/issues/feat-044-remove-expect-exif-options/verification.md`）。Codex レビュー codex-01〜10（初版 01〜04、書き直し版 05〜10。書き出しの `--overwrite` は同じ指摘が続いたためユーザー判断で削除）。実装は Sonnet サブエージェント委任。手動テスト合格（2026-11-26、共用 YAML 1 つで書き出し→前処理→推定を完走し median 0.671px・合格、loop.toml・final.toml が feat-043 とバイト一致）
  - 文書: README の `estimate_intrinsics_loop.py ほか` の節とスクリプト一覧、CLAUDE.md のディレクトリ構成を更新。feat-041 / feat-042 / feat-043 の文書に feat-044 の注記を追加

- **bug-007**: estimate_intrinsics_loop.py の最終精緻化で相対パスの基準がずれる不具合の修正
  - 原因: 最終精緻化の `refine_extrinsics.py` を `subprocess.run(..., cwd=str(ROOT))`（プロジェクトルート）で起動し、利用者の相対パス（と相対の `--out-dir` / `--tmp-dir` から作ったパス）をそのまま渡していた。プロジェクトルート以外から相対パスで実行すると、ループは収束するが最終精緻化が「入力TOMLを読み込めません」で終了コード 1 になっていた（`phase4/` から実行して再現を確認）。入力がプロジェクトルート側にもたまたま存在すると、`--overwrite` 付きで `--out-dir` の外に書き込む危険もあった
  - 修正: `cwd` の指定を外し、子プロセスが親のカレントディレクトリを継承するようにした（1 行）。`refine_extrinsics.py` はカレントディレクトリに依存しない（自分の位置から `ROOT` を求める）ため変更なし。絶対パス化する案は、変更箇所が広くシンボリックリンクを含むパスで親の解釈とずれうるため採らなかった
  - 文書: feat-041 design.md §4.2.6、feat-042 design.md §6 テスト16 を修正後の仕様に変更。README の「相対パスの注意（bug-007）」を削除し、feat-042 / feat-043 requirements.md に修正済みの注記
  - テスト: feat-042 テスト16 を「`cwd` を渡さない」に変更、`tests/test_feat041_intrinsics_loop.py` にテスト28（別ディレクトリから相対パスで実行）を追加、全体 743 passed / 1 skipped（`tests/results/bug-007_test_result.txt`）。Codex レビュー codex-01〜07。実装は Sonnet サブエージェント委任。手動テスト合格（2026-11-26、`uv run --directory phase4` で相対パス実行し median 0.671px・合格、出力 8 ファイル）

- **feat-043**: スマートフォン静止画の前処理と推定で 1 つの設定 YAML を共用
  - `prepare_phone_photo.py` に `--config <設定YAML>` を追加（方式は feat-042 と同じ。CLI > 設定YAML > 既定値、`parse_args_with_config` を再利用）。同じファイル・同じ値には CLI・YAML・両ツールで同じ名前を付け、共用 YAML に各パスを 1 回だけ明示的に書けば `prepare_phone_photo.py` と `estimate_intrinsics_loop.py` の両方が動く（暗黙の命名規則は追加しない。ディレクトリ + 決まったファイル名で中間ファイルを置く案はユーザー判断で却下）
  - 名前の変更（旧名は残さない）: 前処理 `--out-toml` → `--init-toml`、`--points-2d-out` → `--points-2d`、`--points-2d-in` → `--points-2d-original`、推定 `--toml`（キー `toml`）→ `--init-toml`（キー `init_toml`）。推定から `refine_extrinsics.py` への subprocess 引数は不変
  - 相手のツールのキーは値の検査もせず黙って無視（`parse_args_with_config` に `ignored_keys` を追加）。どちらにも無いキーは従来どおり終了コード 2。両ツールとも `allow_abbrev=False`（相手のオプション名が省略形として通らないように）。前処理の `--camera` にも推定と同じパス区切りの拒否を追加（終了コード 1）
  - テスト: `tests/test_feat043_shared_yaml.py` 新規 21 件、既存の feat-041 / feat-042 テストを新しい名前に置き換え、全体 742 passed / 1 skipped（`tests/results/feat-043_test_result.txt`）。Codex レビュー codex-01〜11（依頼文に「致命的な点のみ」の前提）。実装は Sonnet サブエージェント委任（途中で推定の省略形の問題が見つかり、文書を直してから再実装）。手動テスト合格（2026-11-26、10F で共用 YAML 1 つで前処理→推定を完走し median 0.671px・合格、旧名・相手のオプションは終了コード 2）

### 2026-11-25

- **feat-042**: 精緻化ツール 3 本の設定 YAML（--config）対応
  - `refine_extrinsics.py`・`adjust_extrinsics_multiview.py`・`estimate_intrinsics_loop.py` に `--config <設定YAML>` を追加。方式は feat-029 / feat-033 と同じ（CLI > 設定YAML > 既定値、`key: value` のフラット形式、`render_fps_video.py` の `load_yaml_flat`・`_yaml_bool`・`parse_config_yaml` を再利用。新規ライブラリなし）。キーはオプションの dest 名（11 / 12 / 8 キー）、複数カメラ名はスペース区切り、相対パスはカレントディレクトリ基準（ヒアリング確定）
  - 共通の統合パース `parse_args_with_config` と変換関数 `_yaml_str`（NUL 文字を拒否）・`_yaml_names` を `refine_extrinsics.py` に置き、他の 2 本は import。必須引数は `required=True` を外して統合後に検証。手順は「`--config` の省略形のトークン検査（`--co`〜`--confi`、`--` で打ち切り）→ 本パーサーで 1 回解釈 → 設定YAMLを読んで set_defaults → 再解釈 → 必須項目検証」。不正な UTF-8 は終了コード 2
  - 後方互換の例外: 必須項目欠落時のエラー文言と、`unrecognized arguments` との同時発生時の報告順が変わる（終了コード 2 は同じ）。`--c`（従来 `--camera` / `--cameras` の省略形）は `--config` と曖昧になり使えない。`estimate_intrinsics_loop.py` の最終精緻化の subprocess 呼び出しは CLI 引数のまま
  - テスト: `tests/test_feat042_config_yaml.py` 新規 47 件、全体 721 passed / 1 skipped（`tests/results/feat-042_test_result.txt`）。既存テストの変更なし。Codex レビュー codex-01〜20（事前パーサー方式を省略形の抜け道により取り下げ。全文ゲート 5 回目でユーザー指示の「致命的な点のみ指摘」前提を付けて通過）。実装は Sonnet サブエージェント委任。手動テスト合格（2026-11-25、10F で `--config` だけで完走し feat041_out_it2 と同じ結果）
  - 範囲外として bug-007（`estimate_intrinsics_loop.py` の最終精緻化が cwd=ROOT のため、ルート外から相対パスで実行するとパスがずれる）を起票

- **bug-006**: estimate_intrinsics_loop.py の最終精緻化の一時ファイル・中間ファイルによる入力上書きの防止
  - 原因: 出力済み検査が出力 8 ファイルだけを対象にしており、途中で書く `{camera}_final.toml.tmp`（`refine_extrinsics.py` が `open("w")` → 移動）と `--tmp-dir` 配下（`iter*_render.png` 等）を検査していなかった。既存ディレクトリにそれらの名前で入力へのリンクや入力そのものがあると、入力が上書きされ得た
  - 修正: `--out-dir` と `--tmp-dir`（指定時）を、存在しないパスとして `mkdir(parents=True, exist_ok=False)` で新しく作る（既に存在すれば空でも・リンク先の無いシンボリックリンクでも終了コード 1）。新しく作ったディレクトリの中身はこのプロセスが書いたものだけになる。`--tmp-dir` の作成失敗時は作った `--out-dir` を `rmdir`（失敗しても元のエラーを表示して終了コード 1）。`--camera` はパス区切り・`..` を含む名前を拒否（出力が `--out-dir` の外に出るのを防ぐ）。`refine_extrinsics.py` は変更なし
  - 「書き込む前にパスを検査する」案は、`..` を含むパスと親成分のシンボリックリンクによる回避が続けて見つかったため、行き詰まり検出により取り下げた
  - テスト: `tests/test_feat041_intrinsics_loop.py` にテスト 23〜27 を追加、全体 674 passed / 1 skipped（`tests/results/bug-006_test_result.txt`）。Codex レビュー codex-01〜06 で収束。実装は Sonnet サブエージェント委任。手動テスト合格（2026-11-25）

- **feat-041**: スマートフォン静止画の内部パラメータ（K・歪み）と外部パラメータの同時推定（レンダ＋マッチング反復）
  - 新規 `phase4/prepare_phone_photo.py`（Exif 検査、16:9 中央切り抜き → 1920x1080、35mm 換算焦点距離から初期 TOML、2D 点の画素中心規約での座標変換）、`phase4/estimate_intrinsics_loop.py`（手動点 PnP → 3DGS レンダ＋マッチ → 深度で 2D-3D 対応 → f・cx・cy・k1・k2・R・t の 11 変数を soft_l1 で同時最小二乗、を収束まで反復 → `refine_extrinsics.py` で外部パラメータを最終精緻化 → 重ね合わせ評価）、`phase4/evaluate_overlay.py`（DIS オプティカルフローによる写真↔レンダのずれの統計・合否判定・確認画像）。既存コードは変更なし（import と subprocess のみ）
  - マッチャーは i=0 が MASt3R、i≥1 が LoFTR（イテレーション1）。MASt3R は長辺 512px 推論のため座標が 3.75px 刻みになり、1px 未満のずれを測れず見かけの収束（RMSE 0.000）を起こしていた。i=0 では収束と判定しない
  - 収束しきい値 Δ_intr < 2.0px（イテレーション2。0.5px では LoFTR の反復ごとの揺れ 1.0〜1.9px を下回れず未収束）。未収束時も最後の反復の値でループ結果 TOML を書いて終了コード 3。`--overwrite` は持たない（出力が 1 つでもあれば開始前に終了コード 1）
  - 合否基準をユーザー決定で「valid_ratio ≥ 0.10 かつ中央値 ≤ 1.0px」に変更し、p95 は記録のみとした（イテレーション2。初版の p95 ≤ 3.0px には根拠がなく、追加測定 m1 で p95 を押し上げるずれは画像最下段に集まり局所ごとに向きが変わることを確認。原因は未特定、仮説は 3DGS の下側の撮影不足）。結果を見た後に決めた基準であることを文書に明記し、criteria lock 後の正式実行で判定
  - 実データ（10F、Galaxy S25、4000x3000 → 1920x1080）の正式判定で合格: i=4 で収束、f=1279.99、主点 (960.53, 541.23)、k1=0.0781、k2=−0.0604、最終精緻化は受理（単峰）、評価 median 0.671px（p95 4.085px は記録のみ）、所要時間 2 分 26 秒。初版の結果（median 1.171px、p95 13.125px）から改善
  - テスト: `tests/test_feat041_intrinsics_loop.py`（GPU・実データ不要）、全体 669 passed / 1 skipped（`tests/results/feat-041_test_result.txt`）。Codex レビューは初版 codex-01〜08、イテレーション1 codex-09〜13、イテレーション2 codex-14〜37（途中で出力削除案・ログ出力案・書き込み失敗処理案を行き詰まり検出により取り下げ、モデル変更後の全文ゲートで収束）。実装は Sonnet サブエージェント委任。手動テスト合格（2026-11-25）
  - 既知の制約: 同じ出力先での同時実行は排他しない。ファイル書き込み自体の失敗は特別扱いしない。最終精緻化の一時ファイルによる入力上書きの可能性は bug-006 として起票（修正までは新規の `--out-dir` を使う）

### 2026-10-21

- **feat-040**: render_fps_video.py のフレーム範囲指定（start_frame / end_frame）
  - `--start-frame` / `--end-frame`（設定YAML `start_frame` / `end_frame`）を追加し、MP4 モードとポーズダンプモードで処理するフレームを NPZ の `frame_ids` 基準（両端含む）で絞り込めるようにした。片方だけの指定も可
  - 指定範囲が `frame_ids` からはみ出した場合は重なる部分だけを対象にし（例: frame_ids 1〜54007 で 0〜900 → 1〜900）、重なりが無い・start > end は終了コード1。範囲指定時は対象フレーム数と実範囲を表示。絞り込みは NPZ 読み込み後・`compute_fps_poses` の前に行い、チャンク分割・manifest・黒画面・情報ファイルは対象フレームだけを入力として従来規則で作る（`--gpus` 併用可）
  - `--output` 省略時の既定名に実範囲を入れる（`<NPZ名>_fps_<最小>-<最大>.mp4`）。範囲指定なしは従来どおり `<NPZ名>_fps.mp4`。`--still-range` との併用は終了コード2
  - 追加関数は `select_frame_range` / `range_output_name` のみで、既存関数のシグネチャ・動作は不変。範囲指定なしの動作は従来と同一（既存テストの期待値変更なし）
  - テスト: `tests/test_feat040_frame_range.py` 新規22件、全体 634 passed / 1 skipped（`tests/results/feat-040_test_result.txt`）。実データ（tokyo person1 NPZ）でダンプ 0〜900 → 900フレーム（frame_id 1〜900）、MP4 1〜300 → 300フレーム・情報ファイル総フレーム数300を確認。Codex レビューは反復 codex-01（高1: 正常終了後の同一出力先再実行で上書きされる件を既存挙動として明記しテスト追加）、解消確認 codex-02、全文ゲート codex-03（高・中・低ゼロ）で収束。実装は Sonnet サブエージェント委任。手動テスト合格（2026-10-21）

- **feat-039**: C3D → NPZ 変換スクリプト
  - 新規 `phase4/c3d_to_npz.py`。C3D（1ファイル=1人分）を `render_fps_video.py` が受け付ける NPZ（`x3d_world` (F,J,3) float64 [m] / `frame_ids` int64 / `joint_names`）に変換する。座標変換は `render_keypoints.c3d_to_calib` と同一（`(pz, px, py) × 0.001`）、読み込みは `render_keypoints.load_c3d_all_frames` を再利用。全マーカー・全フレームを書き出し、`frame_ids` は C3D フレーム番号をそのまま使う（Pose2Sim 出力は 1 始まり。tokyo 20261006 は 1〜54007）
  - 欠損点（residual が 0 以上でない・座標に NaN・座標が厳密に (0,0,0)）は NaN にする（bug-005 と同じ判定）。欠損点数と内訳を表示し、頭部7点が欠けている場合は警告のみで変換は行う
  - 出力は既定で入力と同じ場所の `.npz`（`--output` で指定可）。一時ファイル（`mkstemp` で出力と同じディレクトリに一意名）へ書き出し、読み戻し検証に成功した場合だけ `os.replace` で確定。入力エラー（不存在・読めない・フレーム/マーカー0件・マーカー名の重複/空・途中で切れた C3D）は終了コード1
  - テスト: `tests/test_feat039_c3d_to_npz.py` 新規26件、全体 612 passed / 1 skipped（`tests/results/feat-039_test_result.txt`）。実データ（tokyo person1 C3D、54007 フレーム × 26 マーカー）で変換し、欠損 163275 点（すべて (0,0,0)）を NaN 化、feat-040 と合わせて FPS 動画の生成を手動テストで確認。Codex レビューは反復 codex-01（高1: 途中で切れた C3D の未検出、中1: 確定処理の例外処理範囲）、解消確認 codex-02、全文ゲート codex-03（高2: 固定一時ファイル名・YAML パスの移動）、解消確認 codex-04 で収束。実装は Sonnet サブエージェント委任。手動テスト合格（2026-10-21）

- **feat-038**: render_keypoints.py 複数人全員のFPS視錐台の同時描画
  - `--fps-person` / 設定YAML `fps_person` に `all`（小文字の完全一致のみ）を追加し、全人物の FPS視錐台を同じ画像に同時に描けるようにした。変換関数 `_fps_person_value` を CLI の type と設定YAMLの変換に共用。内部では視錐台対象人物の番号リスト `fps_targets` に正規化し、人物ごとに視錐台を事前計算（`frustums`）、フレームループで `draw_frustum` を人物番号順に連鎖して描く（視錐台はスケルトン・ラベルより下）
  - 全員マゼンタ・FOV/奥行きは全員共通（ヒアリング確定事項）。欠席・頭部欠損のフレームはその人物の視錐台だけ非描画。全員指定時は頭部マーカー不足の人物を全員分表示して終了コード1（読み込みループ内の既存検査は従来どおり最初の1件で終了）。対象が2人以上のときは開始時に対象人物一覧、終了時サマリを `FPS視錐台 P<番号>:` で人物ごとに表示
  - 番号指定・視錐台なし・1人モードの `all` は従来と出力が同一（実データ tokyo 20261006 で `--fps-person 1` / `2` / 視錐台なしの PNG が変更前とバイト一致）
  - テスト: `tests/test_feat038_multi_frustum.py` 新規25件、全体 586 passed / 1 skipped（`tests/results/feat-038_test_result.txt`）。既存テストの変更なし。Codex レビューは反復 codex-01（指摘ゼロ）、全文ゲート codex-02（中2件を反映）、解消確認 codex-03 で収束。実装は Sonnet サブエージェント委任。手動テスト合格（2026-10-21）

### 2026-10-18

- **feat-037**: render_keypoints.py 複数人の3Dキーポイント重ね描き
  - 位置引数 `keypoints_path` を `nargs="*"` に拡張し、1人1 C3D を複数並べて同じ3DGS背景に全員を描けるようにした（指定順に P1, P2, …）。1ファイル時は従来の読み込み経路を温存し、出力は変更前とバイト同一（実データで確認）
  - 複数人モード: C3D のみ（NPZ 混在は終了コード2）、point rate の完全一致検査（不一致は終了コード1）、ファイル内フレーム番号重複は終了コード1、既知マーカー0個のファイルは人物番号つきエラー。出力フレームは全員のフレーム番号の和集合で、欠席の人物はそのフレームで描かない。人物深度（有効点のカメラ深度の平均）の大きい順に描画（同値は番号順。関節単位の人物間隠蔽はしない）。頭部（Head、無ければ画像上で最も上の有効点）の上に白文字・黒縁の `P<番号>` ラベルを最前面に常時描画
  - `--fps-person`（既定1）で FPS視錐台の対象人物を指定。欠席フレームは全マーカー無効のフレームとして `compute_fps_poses` に渡し非描画に一元化
  - 設定YAML: `keypoints_path` を `;` 区切りの複数パスとして解釈（運用中の YAML に空白入りパスがあるため空白区切りは不採用）、`fps_person` キーを追加
  - 手動テストで Pose2Sim 出力C3Dの (0,0,0) 欠損による描画崩れを発見し、bug-005 として分離・先行修正したうえで完了確認を行った
  - テスト: `tests/test_feat037_multi_person.py` 新規37件、`tests/test_feat033_config_yaml.py` の期待値2か所を `keypoints_path` のリスト化に追随。Codex レビューは反復 codex-01 と全文ゲート codex-02（いずれも高・中・低ゼロ）で収束。実装は Sonnet サブエージェント委任。手動テスト合格（2026-10-18）

- **bug-005**: render_keypoints.py が座標 (0,0,0) の欠損マーカー（Pose2Sim 出力C3D）を有効点として描画する
  - 現象: Pose2Sim の `create_c3d_file` は residual を常に 0.0 で書き、欠損マーカーの座標を厳密に (0,0,0) で記録する。`extract_keypoints` の有効判定（residual >= 0 かつ NaN なし）では欠損と判別できず、ワールド原点の投影位置に向かってボーンが引かれてスケルトンが崩れていた（tokyo 20261006 の C3D で P1・P2 とも約4割のフレームが該当）。feat-037 の手動テストで発見。feat-037 起因ではなく1人モードでも再現する以前からの不具合
  - 修正: `extract_keypoints` の有効判定に「生座標（mm）が厳密に (0,0,0) でない」を追加（許容誤差なし。1成分でも非ゼロなら有効）。FPS視錐台・feat-037 の人物深度・ラベル基準点は同関数の valid を使うため併せて解消
  - feat-013 の「全成分0は判定基準にしない」という過去の判断を、厳密一致に限ることと residual で欠損を表さない入力の存在を理由に見直した（investigation.md 1.3 に記録）。Closed 案件 feat-021 の requirements.md / design.md に「bug-005 による変更」注記と無効サンプル定義の更新を反映
  - テスト: `tests/test_bug005_zero_coord_missing.py` 新規6件、`tests/test_feat016_keypoints.py` の1件のダミーデータをゼロ配列から `np.ones` に変更。全体 561 passed / 1 skipped（`tests/results/bug-005_test_result.txt`）。実データで tokyo の崩れ解消を目視確認、session001 C3D で修正前後の PNG バイト一致を確認。Codex レビューは反復 codex-01〜03 + 全文ゲート codex-04 で高・中ゼロ収束（同種指摘の再発で行き詰まり検出を発動し、feat-021 への例外を冒頭注記で一括適用する方式に切替）。実装は Sonnet サブエージェント委任。手動テスト合格（2026-10-18）

### 2026-09-16

- **feat-036**: render_keypoints.py ボーン線の太さ変更（視錐台ワイヤフレームは現状維持）
  - ボーン線と FPSカメラ視錐台ワイヤフレームが共有していた定数 `LINE_THICKNESS`（=2、feat-034 由来）を廃止し、`BONE_THICKNESS`（=20、ボーン線）と `FRUSTUM_THICKNESS`（=2、視錐台）に分離。`draw_overlay()` のボーン描画2か所（occlusion 有効・無効の両経路）を `BONE_THICKNESS`、`draw_frustum()` の2か所を `FRUSTUM_THICKNESS` に差し替えた
  - 変更理由は出力画像・動画上でボーン線（2px）が見にくいこと。太さは定数のみで定め、CLI オプション・設定YAMLキーは追加していない（ヒアリング確定事項）。キーポイント円（`POINT_RADIUS` =4）・色・描画順・オクルージョン判定・静止画モードは変更なし
  - 見た目上の既知の影響（要求仕様書で許容）: 円がボーン線の幅の内側に収まる、オクルージョン境界で線端が最大10px はみ出す、画像上で短いボーンが塊状に見える
  - テスト: `tests/test_feat036_bone_thickness.py` 新規5件（`cv2.line` に渡る thickness を monkeypatch で捕捉し、ボーン=20・視錐台=2 を両経路で検証。全体回帰 518 passed / 1 skipped）。実データ（session001、カメラ int_cam02_img、frame 145700〜145704）で出力PNGを目視確認。Codex レビューは反復 codex-01（高・中・低ゼロ）と全文ゲート codex-02（高・中ゼロ、低1を反映）で収束。実装は Sonnet サブエージェント委任。手動テスト合格（2026-09-16）

### 2026-08-31

- **update-003**: Codexレビューの Herdr 対話方式への移行（開発ドキュメントテンプレート改訂の取り込み）
  - 反映元: `/home/sakagawa/git/DEV_TEMPLATE/template/` コミット `19e4977`（テンプレート側 update-004〜007 相当。前回取り込み `715db11` 以降の差分）
  - `CLAUDE.md`: 「Codexによるレビューの実行方法」を Herdr 対話方式に全面差し替え（レビューストリーム `rev-lift2d-{案件ID}`・エージェントのライフサイクル・依頼の送り方・`/new` による全文ゲート・結果保存〔full.log 廃止、トークン実測記録〕・並列時のサブエージェント委任）。「行き詰まり検出（全作業共通・必須）」節を新設。関連参照（feat/bug/update フロー・実験プロトコル・実装委任・Bash ルール・案件ディレクトリ構成・ディレクトリツリー）を整合
  - `AGENTS.md` 新規: Codex CLI が起動時に読むレビュー定型指示（「[AGENTS.md適用]」マーカー含む）。`docs/HERDR_SETUP.md` 新規: Herdr セットアップ手順書（テンプレートからコミット固定コピー、sha256 検証済み）
  - `docs/BACKLOG.md`: ステータス凡例（Open / In Progress / Review / On Hold / Closed / Cancelled）を追加、feat-013/014 の「中止」を Cancelled に表記統一、表の分断（空行）を修正。`.gitignore`: full.log ルールを削除（`*.log` 包括ルールで既存ファイルの ignore は維持）
  - レビューは本案件から新方式で実施（ブートストラップ。反復 codex-01〜03 + 全文ゲート codex-04 で高・中ゼロ収束、人レビュー承認済み）。コード変更なしのためテストは不要

### 2026-08-25

- **feat-035**: 8台多視点同時外部パラメータ調整（MASt3Rクロスカメラ + 3DGSアンカーのバンドル調整）
  - 新規 `phase4/adjust_extrinsics_multiview.py`（Stage P→F→A→D→E のバッチ）と `matcher_lab/mast3r_cli.py`（MASt3R ペアマッチング CLI。subprocess 連携）。初期ポーズは案A（全8台を手動プロット + `refine_extrinsics.py` で確定し `--init-cameras` に明示指定。Stage B ブートストラップは対称環境の偽マッチ誤収束の実測により主経路外へ降格・コード温存）
  - Stage P: 28ペア MASt3R マッチ（N=124〜1943、全ペア採用・NPZキャッシュ再利用可）。Stage F: エピポーラ整合フィルタ（FR-010、Sampson 距離 EPI_TOL_PX=3.0）で対称偽マッチを除去し採用8/28ペア・8台単一連結（視線角差>95°の対面ペアはほぼ全滅=偽マッチ支配を実証）。Stage A: レンダ↔実写 LoFTR アンカー各台約3000点（BA参加8/8）。Stage D: 疎ヤコビアン trf+huber BA（`x_scale='jac'` 必須〔スケール不均衡で収束しない事象を診断し設計改訂〕、MAX_NFEV=1000）+ 非悪化フォールバック（>0.3px 悪化で BA 前ポーズ復帰。発動0/8）。Stage E: ホールドアウト評価・レポート(a)〜(i)・ポーズ確定カメラのみの専用TOMLライタ
  - 結果（inuyama 8台）: BA 収束 status=2、ホールドアウト三角測量再投影残差 中央値 **0.8684px** / RMSE 1.131px。ポーズ変化は位置≤0.15cm・回転≤0.065°。BA前後のホールドアウト差は 0.025px であり、feat-026 の8台独立精緻化が多視点的にも約0.9pxで整合していたことを独立検証（BA の実質寄与は本データでは検証が主）
  - パラメータ決定実験（p1_param_sweep、FR-008、criteria lock 方式・one-at-a-time 17設定）: W_CROSS=2.0・交会角重み無効化（w_k=1、`crossing_angle_weight` は温存）を採用、EPI_TOL_PX/N_PAIR_MIN/HOLDOUT_RATIO は既定値維持。当初採用の HUBER_PX=1.0 は W_CROSS=2.0 との相互作用（Huber 飽和による勾配退化）で BA 停滞が反映後再検証で発覚し、分解診断のうえ既定値 2.0 に差し戻し（criteria §4b に結合検証規則を追補）
  - 実験記録: `experiments/`（p0_pair_connectivity・p0_bootstrap・p0_manual_all8〔Step 3M: 8台手動精緻化 全台受理・目視承認〕・p0_epi_filter・step6_mvp・step7_final）。いずれも criteria lock / 直前予測→実測→照合の実験プロトコルで実施
  - テスト: `tests/test_feat035_multiview.py` 新規（全体回帰 513 passed / 1 skipped）。Codex レビュー codex-01〜39 で高・中ゼロ収束（criteria lock 6本・設計改訂4回を含む）。実装は Sonnet サブエージェント委任。手動テスト合格（Step 3M: 2026-08-24、Step 6 MVP: 2026-08-25、最終: 2026-08-25）

### 2026-08-13

- **feat-034**: render_keypoints.py FPSカメラ視錐台ワイヤフレームの重ね描き
  - 動画モードに `--fps-frustum` を追加（オプトイン）。頭部7点（LEye/REye/LEar/REar/Nose/Head/Neck）から `render_fps_video.compute_fps_poses`（正本を import 再利用）でFPSカメラの c2w を全フレーム一括計算し、視錐台（視点=両目中点、稜線4本+遠端矩形4辺の8線分、マゼンタ）を既存ボーンと同じ部分隠蔽機構でオクルージョン考慮描画する（`--no-occlusion` に連動）。頭部点の欠損・縮退フレームは視錐台のみ非描画（スケルトンは従来どおり）で、開始時・終了時にサマリを表示
  - FOV は `--fps-camera` で指定した TOML カメラの K・解像度から取得（錐台の形状は K に正確に従う）。奥行きは可視化上の打ち切り長で `--frustum-depth`（既定 0.5m、有限かつ 0 より大きい値のみ）。手動テストの指摘（要求ヒアリング漏れ）によるイテレーション1で `--fps-toml`（FPSカメラを検索する別TOMLファイルの指定。省略時は位置引数 toml_path と同じ＝後方互換）を追加
  - 設定YAMLキー4個（`fps_frustum` / `fps_camera` / `fps_toml` / `frustum_depth`）を追加。`--fps-frustum` 未指定時の既定動作・出力は完全不変（既存テスト無変更で全件パス）
  - テスト: `tests/test_feat034_fps_frustum.py` 新規29件（全体回帰 454 passed / 1 skipped）。実データ（session001）で 20/20 フレーム描画・別TOML経路・従来形の動作を確認。手動テストで「錐台頂点が右耳から出て見える」報告があり、数値診断で右耳マーカーが両目中点とほぼ同一画素に投影される見た目の偶然一致（実装は仕様どおり）と確認。Codex レビュー6回（初回分3回 + イテレーション1分3回）で高・中ゼロ収束（codex-01〜06）。実装は Sonnet サブエージェント委任。手動テスト合格（2026-08-13）

- **feat-033**: render_keypoints.py の YAML 設定ファイル読み込み
  - `--config <YAML>` を追加。フラット `key: value` の簡易パーサー（feat-029 と同方式）で16キー（ply_path/toml_path/keypoints_path/camera/near_plane/output_dir/background/no_occlusion/occlusion_margin/start_frame/end_frame/mp4/mp4_fps/no_png/no_keypoints/distort）を読み込む。優先順位は CLI 明示指定 > 設定YAML > 既定値（フラグ系は CLI から true 方向のみ上書き可）。`background` はスペース区切り float 3個
  - 汎用部品（`load_yaml_flat` / `_yaml_bool` / `parse_config_yaml`）は `render_fps_video.py` の feat-029 実装を import 再利用（`parse_config_yaml` に省略可能引数 `converters` を追加。省略時は従来挙動で feat-029 テスト無変更）。必須3項目（ply_path/toml_path/camera）は CLI か設定YAMLのどちらかで指定すればよく、統合後に検証する（欠落時のエラー文言は「必須項目が未指定です」形式に変更、終了コード2は維持）
  - テスト: `tests/test_feat033_config_yaml.py` 新規21件（全体回帰 425 passed / 1 skipped、既存テストは無変更で全件パス）。実データで設定YAMLのみでの実行と `--mp4-fps 25` の CLI 上書きを確認。Codex レビュー2回で高・中ゼロ収束（codex-01〜02）。実装は Sonnet サブエージェント委任。手動テスト合格（2026-08-13）

- **feat-032**: render_keypoints.py の NPZ 入力対応
  - キーポイント入力として C3D に加え NPZ（`x3d_world` world座標[m]、`npz_to_c3d.py` 入力と同一フォーマット）を直接読み込めるようにした。拡張子 `.npz`（大小無視）で自動判別。`npz_to_c3d.py` の `load_npz` / `world_to_c3d_raw` を再利用して C3D raw(mm) に変換し、既存パイプラインへ無変更で合流（往復変換は恒等、feat-018 で確立）。NPZ→C3D の事前変換工程が不要に
  - `pnp_ok` は参照せず全フレーム描画（有効性は座標の有限性のみで判定、NaN 関節は描画スキップ。ユーザー決定 2026-08-13）。フレーム番号は NPZ の絶対 `frame_ids`（連番PNG名・`--start-frame`/`--end-frame` とも）。NPZ はレート情報が無いため `--mp4-fps` 未指定時は fps=30 + 警告
  - 位置引数 `c3d_path` を `keypoints_path` に改名。NPZ 読み込み例外の正規化（zip 破損・切り詰め等も終了コード1）と、C3D 経路を含むファイル不存在時のメッセージ化（トレースバック廃止）
  - テスト: `tests/test_feat032_npz_input.py` 新規17件（11項目、異常系7ケース parametrize。全体回帰 404 passed / 1 skipped）。実データ（session001 300フレーム NPZ、22/28マーカー）で MP4 生成を確認。Codex レビュー2回で高・中ゼロ収束（codex-01〜02）。実装は Sonnet サブエージェント委任。手動テスト合格（2026-08-13）

### 2026-08-11

- **feat-031**: render_fps_video.py レンダリング情報テキストの自動保存
  - MP4 一括生成モードの連結成功時に `<MP4名>_info.txt`（例: `test_fps.mp4` → `test_fps_info.txt`）を常時自動保存（オプション不要）。記載10項目: 動画ファイル名・総所要時間・描画フレーム平均・総フレーム数・フレームレート・NaN黒フレーム数/番号・縮退黒フレーム数/番号・解像度
  - 黒フレーム番号は NPZ の frame_id 基準・連続区間圧縮（例 `145609-145613, 145699`、0件は `なし`）。値はすべて実行ログと同一ソース（NaN/縮退は main の既存マスクから導出、平均は既存 `format_render_average`＝並列時は実効秒/フレーム）
  - 書き出しは `durable_replace` で耐久化。連結成功後にのみ書き、書き出し失敗は終了コード1（MP4 は保持）。再開実行でも保存され、所要時間・平均は「その実行の」値（全チャンクスキップ時は `N/A（描画0フレーム）`）
  - テスト: `tests/test_feat031_info_file.py` 新規13件（純関数10件 + `_run_mp4_mode` 統合3件。全体回帰 387 passed / 1 skipped）。GPU実機確認3件（NaN 入りNPZ での区間圧縮表記・再開時の上書きを実確認）。Codex レビュー2回で高・中ゼロ収束（codex-01〜02）。実装は Sonnet サブエージェント委任。手動テスト合格（2026-08-11）

- **feat-030**: render_fps_video.py のチャンク並列レンダリング（feat-027 旧FR-006 の後続）
  - `--gpus <カンマ区切りGPU IDリスト>` を追加（YAML キー `gpus` も対応、`--gpu`/`gpu` と排他、MP4モード専用）。要素数=ワーカー数、同一IDの繰り返しで同一GPUに複数ワーカー（例 `0,0`）、複数GPUは `0,1,...`。未指定時は従来どおり直列（完全後方互換、既存テスト無修正で全件通過）
  - 方式: multiprocessing（spawn）のワーカー子プロセスへチャンクを動的分配（タスクキュー）。チャンク書き出し経路（render_chunk 正常系・durable_replace・ffprobe 検査・連結）は無改変流用で出力等価。`gpus` はマニフェスト非対象のため直列⇔並列・ワーカー構成変更をまたぐ再開が可能
  - 失敗時即時中止: ワーカー例外・異常死（exitcode 監視）で全ワーカー停止→終了コード1→`.tmp` 掃除（完成済みチャンクは保持、再実行で再開）。ワーカーは SIGTERM→KeyboardInterrupt 変換で ffmpeg を確実に後始末し、exitcode 0 は正常終了のみ
  - render_chunk の KeyboardInterrupt 捕捉節を修正（stdin クローズ→terminate→タイムアウト付き wait→kill）: 実機確認で SIGTERM 時に ffmpeg が stdin パイプ読み取りブロックのまま終了せずワーカーが永久待機するデッドロックを発見・解消（design §4.7、実装フェーズの想定外事象として調査・設計・レビューを経て修正）
  - 事前調査（実験 e1、criteria lock 方式）: 単一GPU（RTX 5060 Ti）で2プロセス同時実行の合計スループット R2=1.487（Go 基準 1.30）を確認してから設計。実装後のGPU実機確認でスループット比 1.469・直列→並列の再開互換・ワーカー kill 時の即時中止/`.tmp` なし/ffmpeg 残存なし/再開可を確認
  - 性能: ローカル `--gpus 0,0` で直列比約1.47倍（フルNPZ 19.4万フレームの見込み 約71分→約48分。実測は 2627秒＝約44分、実効 0.013秒/フレーム）
  - A100 サーバー（GPU 7枚）で `--gpus 5,5,6,6`（GPU 5・6 に各2ワーカー）の正常動作を確認（2026-08-11、Closed 後の追加確認）。ローカルでは検証できなかった非0GPU ID・複数GPU分配・GPUあたり複数ワーカーの3経路が実機で確認された
  - テスト: `tests/test_feat030_parallel_render.py` 新規14件（全体回帰 374 passed / 1 skipped）。Codex レビュー7回（criteria 2回 + 設計4回 + §4.7 追補1回）で高・中ゼロ収束。実装は Sonnet サブエージェント委任。手動テスト合格（2026-08-11）

### 2026-08-10

- **feat-027**: NPZ直読みによる一人称視点動画一括生成（Blender廃止）
  - 新規 `phase4/render_fps_video.py`: 巨大NPZ（`npz_to_c3d.py` 入力と同一フォーマット）を直読みし、頭部7点（LEye/REye/LEar/REar/Nose/Head/Neck）からFPSカメラポーズを numpy で計算（`fps_camera_pose.py` の数式移植。位置=両目中点、向き=一次視線）、3DGS（PLY）を gsplat でレンダリングして1本のMP4を生成。Blender・C3D 工程を廃止
  - 内部パラメータは Calib_scene.toml 型 TOML（`--camera` 選択、ピンホール・D無視）。NaN・縮退フレームは黒画面でタイムライン維持（縮退は警告ログ）。単一GPU直列（複数GPU並列は人レビューで後続案件に分割）
  - 信頼性: チャンク（既定10000フレーム）単位の区間MP4 + ffmpeg concat 連結。確定書き出しは全経路 fsync 込みの耐久リネーム（`durable_replace`）、再開時は ffprobe メタデータ検査で破損チャンクを検出して作り直し（ファイル存在だけで完成扱いしない）。エンコーダは libx264 固定（A100 は NVENC 非搭載）で起動前に使用可否を検査
  - 排他モード: `--still-range`（frame_id 範囲の連番PNG）と `--dump-poses`（c2w の JSON ダンプ、GPU不要）
  - 等価性検証（FR-012・案A）: 旧 Blender パイプラインとの c2w 照合で合格。a1（既存 .blend、300フレーム）位置差 max 1.2e-07 m・回転角度差 max 1.5e-02°、a2（filter_npz 平滑化済みNPZを共通出発点に実運用フロー〔npz_to_c3d → io_anim_c3d → リグ再構築〕でデータ再構築、Blender 4.5.5）位置差 max 6.0e-08 m・回転角度差 max 1.6e-02°（いずれも基準 1mm / 0.1°、criteria lock 方式。`docs/issues/feat-027-fps-video-from-npz/experiments/`）
  - 手動テスト: 正しい PLY（HandaiHospital-20251024-01）+ `Calib_FPSCamera.toml` で MP4 生成、a2 の Blender シーン目視確認、K を統一した新旧動画の目視比較（だいたい同じ=ポーズ残差 max 0.6px 級 + エンコーダ差で説明可能）で合格（2026-08-10）
  - テスト: `tests/test_feat027_render_fps_video.py` 新規37件。Codex レビュー20回（codex-01〜20。設計10回 + 実装後訂正 + 実験 criteria）で高・中ゼロ収束。実装は Sonnet サブエージェント委任
- **feat-029**: render_fps_video.py の YAML 設定ファイル読み込み
  - `--config <YAML>` を追加。フラット `key: value` の簡易パーサー（phase0 と同方式、新規ライブラリなし）で15キー（ply_path/npz_path/toml/camera/fps/output/gpu/chunk_size/crf/preset/overwrite/keep_chunks/still_range/still_dir/dump_poses）を読み込む。優先順位は CLI 明示指定 > YAML > 既定値
  - 値には CLI と同一の型検証を適用（型変換失敗・範囲違反・未知キー・bool不正・config連鎖はすべてキー名つきエラー）。必須項目は CLI/YAML の統合後に検証。`--config` なしの挙動は完全後方互換
  - テスト: `tests/test_feat029_config_yaml.py` 新規24件（全体回帰 355 passed / 1 skipped）。手動テストで YAML 経由と CLI 直接指定の出力 MP4 が MD5 完全一致を確認し合格（2026-08-10）。Codex レビュー3回で高・中ゼロ収束（codex-01〜03）。実装は Sonnet サブエージェント委任

### 2026-08-07

- **feat-028**: NPZキーポイントの時間方向平滑化スクリプト
  - 新規 `phase4/filter_npz.py`: 規約NPZ（`x3d_world`/`frame_ids`/`joint_names`、`npz_to_c3d.py` 入力と同一フォーマット）を Butterworth 2次 filtfilt（ゼロ位相、カットオフ既定 6.0 Hz）で時間方向に平滑化し、新しいNPZに書き出す。feat-027（NPZ直読みFPS動画一括生成）の前段として C3D・Blender 工程なしで平滑化できるようにするもの
  - NaN 無効サンプルは feat-020 と同一方式: `--max-gap`（既定10）以下のギャップは線形補間をフィルタ計算にのみ使用、超えるギャップはセグメント分割、10サンプル未満のセグメントは平滑化スキップ（ユーザー確定仕様）、出力では NaN を NaN のまま維持
  - 追加キー（`pnp_ok`, `coord_system` 等）は無加工で出力にコピー（`pnp_ok` の意味はデータ作成者に確認中のため解釈しない）。`x3d_world` の dtype は入力と同一（計算は float64）。`--fps` は必須引数（NPZ に記録がなく、誤った既定値は平滑化強度を黙って変えるため）
  - 原子的書き出し + 読み戻し検証（キー集合・形状・dtype・非有限マスク・frame_ids・joint_names・追加キーの入力一致を毎回検証）
  - テスト: `tests/test_feat028_filter_npz.py` 新規18件。全体 294 passed / 1 skipped（`tests/results/feat-028_test_result.txt`）
  - 実データ確認: 194,279フレーム・22関節でフレーム間変位 11.8→4.6 mm。feat-020 `filter_c3d.py` との2経路出力比較で数値等価を確認（差は float32 丸めのみ、最大 0.17 µm。`docs/issues/feat-028-npz-temporal-filter/experiments/c3d-npz-equivalence/`）
  - Codex レビュー3サイクルで高・中ゼロ収束（codex-01〜03）。実装は Sonnet サブエージェント委任。手動テスト合格（2026-08-07）

### 2026-08-03

- **update-002**: 「予測→実行→照合」プロトコルの開発ルール組み込み
  - CLAUDE.md 開発方針に「実験・検証の進め方（予測→実行→照合）」を新設。数値判定を伴う実験・検証に、判定基準の事前定義（criteria lock）・フェーズ直前の数値予測と実測照合・事後解釈での Go/No-Go 判定禁止を義務付け
  - feat-026 で試験導入した運用（M1 の「条件付きGo」事後解釈の撤回を起点に M2〜M4・M3b で確立）の正式ルール化
  - 適用対象は数値判定を伴う実験・検証に限定（通常の実装・pytest・数値判定を伴わない調査は対象外）
- **update-001**: 開発ドキュメントテンプレート改訂の取り込み（update-XXXフロー導入）
  - CLAUDE.md に「ドキュメント更新フロー（update-XXX 案件）」を新設（README.md 調査 + design.md 反映設計の2点構成、Codex 3観点レビュー、テスト不要）。ドキュメント作成ルール・案件ディレクトリ構成・Codex レビュー節を案件種別 update に対応
  - bug フローの明確化（記録先は案件フォルダの README.md、requirements/design 変更時の保存・レビュー対象化）
  - BUGFIX_STANDARD.md: エラーメッセージ（完全なトレースバック）・修正コード（前後）の記録を必須項目に追加、ステップ4〜5 を Codex 再帰レビュー運用に整合
  - REVIEW_CRITERIA.md: テンプレート版で全置換（観点の汎用化、ドキュメントレビューの重要度分類 1.10 を新設）
  - .gitignore: `.claude/settings.local.json` と `.claude/handovers/` を ignore に追加し、追跡済み分（settings.local.json 1件 + handovers 14件）を追跡解除（ワークツリー・git 履歴には残存）
  - 反映元: DEV_TEMPLATE/template コミット 715db11。取り込み選別・Codex レビューは `docs/issues/update-001-adopt-dev-template/`

### 2026-08-02

- **feat-026**: レンダリング＋自動マッチングによる外部パラメータ自動リファイン
  - 新規 `phase4/refine_extrinsics.py`: 手動プロット（一意6点以上・全点使用）+ 3DGS レンダ + LoFTR 自動マッチングで、K既知の外部パラメータをカメラ一括で精緻化。サンプリング型判定（3チェーン×20サンプルの pooled 合意 f_c≥0.7、二峰は手動点仲裁）で受理し、Calib_scene.toml 型の新規 TOML と診断レポートを出力（入力は不変・非対象カメラも保持）
  - 新規 `matcher_lab/loftr_cli.py`: LoFTR（kornia 0.8.3、outdoor 重み、1280x720、conf≥0.2）推論 CLI。オフライン動作（重み sha256 検証）・決定的・CUDA OOM は終了コード42
  - 新規 uv 環境 `matcher_lab/`（Python 3.12 / torch cu130。LoFTR が Python≥3.11 必須のため phase4 と分離し subprocess 連携）
  - 検証フェーズ（criteria lock 方式、詳細は `docs/issues/feat-026-render-match-extrinsic-refinement/`）: M1 少点数PnP分布 → M2 合成収束域（50cm/10°）→ M3 実写 Go → M3-1/M3-2/D3 サンプリング型判定・二峰仲裁の確立 → M4 檻 SIFT No-Go → M4-1 深度ゲート再較正 No-Go → M3b/M4-2 で LoFTR への変更により病院・檻とも Go（ゲート後 N は SIFT 比 20〜100倍、檻の深度除外率も 60〜75%→28〜32% に半減）
  - 手動テスト: 病院5カメラ 受理5/5（単峰 f_c=1.000、手動点PnP の外れ値検出が M3-0a 名簿と完全一致）、檻6点 受理（M4-2 実測と全数値一致=決定論の確認）
  - ステップ7 差し戻し1件: 入力点数「ちょうど6点」→「6点以上・全点使用」（病院の既存多点 CSV を無加工で使用可能に。investigation.md イテレーション1）
  - テスト: `tests/test_feat026_refine.py` 新規（クラスタ分析・逆写像・ゲート分類・TOML出力・多点PnP/仲裁）。全体 276 passed / 1 skipped（`tests/results/feat-026_test_result.txt`）。ルート pyproject.toml に pytest `testpaths=["tests"]` を追加（実験ファイルの誤収集を解消）
  - Codex レビュー: criteria/スクリプト/要求・設計/差し戻しの全段で再帰レビュー収束（codex-56〜71）。実装は Sonnet サブエージェント委任、成果は「診断値ベースの運用受理」に限定（真値精度は主張しない）

### 2026-07-28

- **bug-004**: estimate_camera_params.py Codex コードレビュー（方式2）と指摘対応
  - bug-003 修正後のコードに対する Codex 第三者コードレビューで検出した重要度「高」3件・「中」2件を修正
  - (H-1) `--output` に入力TOMLと同じパスを指定すると入力を破壊できた問題: 同一パス（`resolve()` 比較）を関数入口でエラー化し、書き込みは `.tmp` 経由の原子的書き込みに変更
  - (H-2) config / `--intrinsic-toml` / `--output` のパス種別未検証: `is_file()` 検証と `--output` のディレクトリ・親ディレクトリ検証を `_run_extrinsic_estimation` に集約（CLI・関数直呼びの両経路を保護）
  - (H-3) 内部パラメータ TOML の値の形状未検証: `matrix`（3x3）・`distortions`（長さ4/5/8/12/14）・`size`（2要素の正の有限数）を検証し、不正はメッセージ＋終了コード1
  - (M-1) K既知モードで `--wide --zero-tangent` 併用が feat-023 要求（警告して無視）に反しエラー終了していた問題: 排他チェックを K未知モード限定に修正
  - (M-2) TOML の `fisheye = true` を無視して通常歪みモデルで誤処理していた問題: 明示的な未対応エラーに変更（feat-001 requirements/design、feat-003 design に変更注記を追記。README にも制約を記載）
  - 正常系（正しいパス・正しいTOML・fisheye なし/false）の出力は修正前と同一
  - テスト: `tests/test_bug004_toml_output_guards.py` 新規23件（同一パス防止・原子性・パス種別・形状検証・排他条件・fisheye、CLI/直呼び両経路）。全体 248 passed / 1 skipped（`tests/results/bug-004_test_result.txt`）
  - Codexレビュー4サイクル（コードレビュー1回 + 修正計画3回。高: 関数直呼び経路のガード漏れ・`--output` 親ディレクトリ検証、中: fisheye 仕様変更の正式化を解消）。実装は Sonnet サブエージェントが investigation.md 準拠で実施。手動テストで同一パス指定時のエラーと入力TOML無傷を確認

### 2026-07-27

- **bug-003**: estimate_camera_params.py 通常モードの入力・収束ガード不足
  - コードレビュー（REVIEW_CRITERIA.md 準拠）で検出した重要度「高」1件・「中」3件を修正。通常モード（K未知）の異常系が feat-002 FR-6 の方針（日本語メッセージ＋終了コード1）に反しトレースバック終了していた問題
  - (a) マッチ点数が `MIN_POINTS_NO_DIST`（6点）未満なら明示エラーで終了（従来: 4〜5点で `least_squares` の ValueError、0〜3点で cv2.error。未使用だった同定数の実装漏れも解消）
  - (b) `least_squares` の収束失敗（`status <= 0`）時に警告を表示（処理は継続、出力・終了コードは不変）
  - (c) config 必須キー（target_camera/points_3d/points_2d）の欠落・空文字、CSV の不在・ディレクトリ指定を通常モード・K既知モードの両方でロード前に検証しエラー終了
  - (d) 内部パラメータ TOML のセクション内キー（matrix/distortions/size）欠落は即終了コード1（複数カメラ中1台の破損でも成功扱いにしない）。セクション自体の不在は従来どおり警告＋スキップ
  - 正常系（6点以上・入力完備・収束成功）の出力は修正前と完全同一。実データ config_E0085.yaml で同一結果（RMSE 1.77px）を確認
  - テスト: `tests/test_bug003_input_guards.py` 新規21件（点数境界・関数/CLI両経路のキー検証・K既知経路・TOML破損 vs 不在の区別・収束警告の monkeypatch 検証）。全体 225 passed / 1 skipped（`tests/results/bug-003_test_result.txt`）
  - Codexレビュー3サイクル（高: 要求への紐付け不足・TOML破損時に終了コード1にならない矛盾、中: is_file 検証・K既知経路のテスト不足を解消）。実装は Sonnet サブエージェントが investigation.md 準拠で実施

- **feat-025**: estimate_camera_params.py 推定パラメータの範囲チェック（警告出力）
  - K未知モードの推定結果に対し、物理的に妥当な範囲を外れたパラメータを警告表示する `[パラメータ範囲チェック]` セクションを再投影誤差の直後に追加。過去に p1=0.5 以上の異常値に長期間気づけなかった問題（RMSE が小さくてもパラメータ相殺で個々の値が異常になり得る）への対策
  - チェック項目（S = max(幅, 高さ)）: fx, fy ∈ [0.3S, 3.0S]、fx/fy 比 ∈ [0.9, 1.1]、cx/cy = 画像中心 ±10%（主点推定時のみ）、|k1|,|k2|,|k3| ≤ 1.0（`--wide` 以外）、|p1|,|p2| ≤ 0.01（`--zero-tangent` 以外。`--wide` でもチェック）。閾値は定数として定義
  - 警告時は対処ヒントを表示（`--wide` 時は併用不可の `--zero-tangent` を勧めず `--fix-center`/標準モデル切り替えを提示）。表示のみで終了コード・TOML/CSV 出力は不変。K既知モードは対象外
  - テスト: `tests/test_feat025_param_range_check.py` 新規17件（`check_param_ranges` ユニット14件 + 合成データによる `run_estimation` 統合3件）。全体 204 passed / 1 skipped
  - Codexレビュー3サイクル（高: FR-002/003 の自動テスト不足、中: `--wide` 時ヒントの矛盾・併用不可組み合わせの記述曖昧を解消）。実装は Sonnet サブエージェントが design.md 準拠で実施

### 2026-07-23

- **feat-024**: render_keypoints.py 歪みモデル対応レンダリング（GT比較用）
  - `estimate_camera_params.py` の推定結果を視覚検証するため、`--no-keypoints`（静止画モード: 3DGS背景のみの `still_<カメラ名>.png` を1枚出力、`c3d_path` 省略必須）と `--distort`（TOML歪み係数による歪みモデルレンダリング、静止画モード専用）を追加
  - 歪みは gsplat 1.5.3 の 3DGUT 経路（`with_ut=True, with_eval3d=True, packed=False` + `radial_coeffs`/`tangential_coeffs`）を採用。事前スパイクで feat-013 の「UT経路=黒い靄」が `near_plane=0.01` の floater との交絡だったことを実証し（UT+ゼロ歪みはピンホールと画素差0.81/255で一致）、方式を確定。`render_image` の誤った docstring 記述も修正
  - `distortions_to_gsplat` で TOML `distortions`（長さ4/5/8）を radial 6要素 + tangential 2要素に詰め替え。`render_image` は `distort=False` を末尾引数追加で既存呼び出し互換
  - 静止画モードで無意味な7オプション（--mp4/--mp4-fps/--no-png/--start-frame/--end-frame/--no-occlusion/--occlusion-margin）は `parser.error()` で明示拒否。`--occlusion-margin` は default=None 化で明示指定を厳密検出（検証後に既定値0.05を補完）。動画モードの動作は変更前と完全同一
  - E0085 実データで検証: 歪みONで基準_018/051（ピンホールでは画角外）が2D観測値と約2px以内の位置に画面内描画されることを確認（feat-023 の起点問題を視覚的に解決）
  - テスト: `tests/test_feat024_distort_render.py` 新規20件（係数変換・バリデーション・rasterization引数のフェイクtorch/gsplat注入検証・出力ファイル名）。全体 187 passed / 1 skipped
  - Codexレビュー: スパイク計画1サイクル（高: packed=False 必須の見落とし）+ 本設計2サイクル（中4件: 上書き方針・バリデーション順序・係数事前検証・rootテスト環境）。実装は Sonnet サブエージェントが design.md 準拠で実施

### 2026-07-22

- **bug-002**: fps_camera_pose.py デフォルトアーマチュア名変更にテスト・ドキュメント未追随
  - ユーザーが手動で行った仕様変更（`DEFAULT_ARMATURE_NAME` を `session001_f145749_world300` → `E00000`。現用 .blend のアーマチュア改名に追随）を正式に取り込み、未追随だったテスト・ドキュメントを同期。`uv run pytest -v` が常に1件失敗する状態を解消
  - 変更: テスト期待値を `E00000` に更新、feat-019 の requirements/design/README に変更注記、参考資料に冒頭注記、CLAUDE.md の既定値記述を更新。`fps_camera_pose.py` docstring と feat-019 ドキュメント・CLAUDE.md の実行例パスを現存しない `2D-Lift.blend` から実在する `session001_world_22pt.blend` に更新
  - 後方互換: 旧名アーマチュアの .blend をデフォルト実行すると構成検証で exit(1) する明示的な非互換（移行手順: `--armature session001_f145749_world300` を明示指定）。現用 .blend に旧名は含まれず（バイナリ検索で0件）、旧名デフォルト運用は現存しない
  - 検証: pytest 全件 167 passed / 1 skipped（`tests/results/bug-002_test_result.txt`）。Blender 4.5.5 ヘッドレスで `session001_world_22pt.blend` を `--armature` 省略実行し exit 0・9000フレームのポーズJSON生成を確認
  - Codexレビュー3サイクル（高: bugfix/仕様変更の位置づけ・feat-019文書の一貫性・実機確認の欠如、中: 後方互換影響の明記・docstring実行例の取り残しを解消）。実装は Sonnet サブエージェントが investigation.md 準拠で実施

- **feat-023**: estimate_camera_params.py 接線歪みゼロ固定オプション（--zero-tangent）
  - 通常モード（K未知）で接線歪み係数 p1, p2 を 0 に固定し放射歪み（k1, k2、`--k3` 併用時は k3 も）のみを推定する `--zero-tangent` フラグを追加。E0085-01 で画像左端の基準点（基準_018/051）の残差を接線歪みが吸収し p2=0.052 という物理的にありえない値に収束した問題（OpenCV `CALIB_ZERO_TANGENT_DIST` 相当の対策）
  - 投影関数4つ（`project_dist2`/`project_dist3` の主点固定・主点推定版）と最小点数定数4つ（DIST2: 13/10、DIST3: 14/11）を追加。既存8分岐には触れず、`--zero-tangent` なしの動作・出力は変更前と完全同一
  - `--fix-center`/`--k3` と併用可（10〜13変数の4モード）。`--wide` とは併用不可でエラー終了（終了コード1）、`--intrinsic-toml` 指定時は既存フラグ同様に警告して無視
  - 出力互換: TOML `distortions` は既存の4（k3時5）要素レイアウトのまま p1, p2 位置に 0.0（`convert_toml_to_csv.py`・K既知モード入力の互換維持）。`run_estimation` の `zero_tangent` 引数は末尾追加で既存呼び出し互換
  - E0085 実データ確認: p2 異常が解消し樽型放射歪み（k1=-0.232, k2=0.281）の妥当な解に収束（RMSE 2.85→3.86 px）
  - テスト: `tests/test_feat023_zero_tangent.py` 新規15件（投影関数一致・4モード真値復元・併用バリデーション・最小点数境界4種・既存経路回帰なし）
  - Codexレビュー3サイクル（中: run_estimation 引数順の互換性・点数不足時のk3出力形式の矛盾・Must範囲テスト不足を解消）。実装は Sonnet サブエージェントが design.md 準拠で実施

### 2026-07-03

- **feat-022**: render_keypoints.py --no-png オプション（MP4のみ出力）
  - `--mp4` 時も連番PNGが無条件に保存され、`cv2.imwrite`（zlib圧縮、フルHD 1枚あたり約30〜80ms）が数万フレーム処理の支配的ボトルネックになっていた問題への対処。`--no-png --mp4` で連番PNG保存をスキップしMP4のみを出力する
  - `--no-png` 単独指定（`--mp4` なし）は出力が何もなくなるため、重い処理（C3D/PLY読み込み）より前に `parser.error()` で拒否（終了コード2）
  - 非破壊方針: 過去の実行で出力ディレクトリに残った `frame_*.png` は削除・上書きしない（この実行で新規生成しないことのみ保証）
  - PNGスキップ時の進捗表示は `[i/n] frame <C3Dフレーム番号> -> mp4` 形式。`--no-png` なしの出力・表示は変更前と完全に同一（後方互換）
  - テスト: `tests/test_feat022_no_png.py` 新規7件（パース/バリデーション3件＋モックによる実体検証4件: imwrite 0回・ffmpeg書き込みフレーム数分・進捗行に `.png` なし・既存PNG非破壊）
  - Codexレビュー3サイクル（高: 残存PNGと受け入れ基準の矛盾、中: 実体検証テストの欠如・変更対象1ファイル制約とテスト追加の矛盾を解消）。実機手動テストで確認済み

### 2026-07-02

- **feat-021**: render_keypoints.py 欠損マーカー許容（22点C3D対応）
  - `phase4/render_keypoints.py` を、C3D に Halpe26 の全26マーカーが揃っていなくても実行できるように変更。リフトアップ推定由来の22点C3D（足先6点なし、Spine/Thorax あり。`npz_to_c3d.py` 出力形式）が「Halpe26マーカーが不足しています」の ValueError で描画できなかった問題を解消
  - 既知マーカーを `KEYPOINT_NAMES`（Halpe26 26点 + Spine/Thorax の計28点）に拡張。C3Dに存在しない既知マーカーは `valid=False` として点・ボーンを描画スキップ（`extract_halpe26` → `extract_keypoints` にリネーム。例外を投げない）
  - 体幹ボーンは C3D の構成で切り替え（`build_skeleton(present)` 新設、`HALPE26_SKELETON` 定数は廃止）: Spine/Thorax 両方あれば Neck–Thorax–Spine–Hip の3本、片方のみは経由2本、無ければ従来の Neck–Hip 直結。体幹ボーンは従来と同位置に挿入し描画順を維持（26点C3Dの描画内容は変更前と同一。pytest でスケルトン完全一致・extract同値性を検証）
  - 起動時にマーカー構成を報告（`キーポイント: N/28 マーカーを描画対象とします` + 欠損一覧）。既知マーカー0個の場合のみ PLY/torch ロード前にエラー終了（終了コード1）
  - CLI引数は無変更。`draw_overlay` に `skeleton` 引数を追加
  - テスト: `tests/test_feat021_flexible_markers.py` 新規9件（extract 22点/26点・build_skeleton 各構成・描画順・FR-005 main早期エラー経路）。`tests/test_feat016_keypoints.py` を新APIに追随
  - Codexレビュー1サイクル（中: 既存テスト追随のスコープ漏れ・FR-005テスト欠如・バイト一致基準の検証手段を解消）。手動テストで22点C3D実データの完走・描画を確認

- **feat-020**: C3Dキーポイントの時間方向平滑化スクリプト
  - `phase4/filter_c3d.py` を新規作成。リフトアップ推定由来のC3Dキーポイント（フレーム間ジッターで"カクカク"）を、2次Butterworthローパス + `scipy.signal.filtfilt`（実効4次・ゼロ位相）で時間方向に平滑化し、新しいC3Dとして書き出すCLI（Blender・GPU不要、phase4 venv）
  - パイプライン設計: `fps_camera_pose.py` 内でのフィルタ案は却下し、C3D→C3D の独立前処理とした。平滑化済みC3Dは Blender io_anim_c3d 取り込み（→ `fps_camera_pose.py`）と `render_keypoints.py` の全下流に一括で効く
  - フィルタ: カットオフ周波数 `--cutoff`（既定 6.0 Hz、モーキャプ慣用値）1個で強さを調整。サンプリング周波数はC3Dの point rate から取得（欠損時のみ `--rate` で補完。有効rateとの併存はエラー）
  - 無効サンプル（residual<0/NaN）: `--max-gap`（既定10フレーム）以下のギャップのみ線形補間してフィルタ計算に使い、超えるギャップはセグメント分割して独立フィルタ（長い欠損の直線補間値がfiltfilt経由で有効サンプルを汚染するのを防ぐ）。出力では無効サンプルを無効のまま維持（補間値を有効値として書かない）。長さ10未満のセグメントはスキップ＋警告
  - 入力規約検証: 対象は本プロジェクト規約のC3D（feat-018出力）に限定。POINT:UNITS=mm、X_SCREEN=+Z/Y_SCREEN=+Y（欠落もエラー）、first_frame 1〜65534（py-c3d 16bit制約）を検証し、規約外はエラー終了（単位・軸の暗黙変更によるデータ破損防止）
  - 安全策: 出力パス拡張子 `.c3d` 必須、入力との同一パス拒否（realpath + samefile でsymlink経由の同一実体も拒否）、一時ファイル→読み戻し検証→`os.replace` のアトミック書き出し
  - 依存追加: phase4 に `scipy>=1.11`（1.15.3 導入）。`docs/TECH_STACK.md` 更新
  - テスト: `tests/test_filter_c3d.py` 新規14件（フィルタ特性・セグメント分割・無効サンプル維持・C3D往復・全バリデーション）。実行は `uv run --project phase4 --with pytest pytest tests/test_filter_c3d.py -v`
  - Codexレビュー計4サイクル（高: メタデータ維持矛盾・無制限ギャップ補間・スクリーン軸欠落許容、中: 16bit制約・makedirs("")・symlink判定を解消）
  - 手動テストで「フィルタ後C3Dが90度回転して見える」報告があったが、調査（素通しバイト一致・メタデータ一致・Procrustes回転角0.000度）で `filter_c3d.py` 起因ではないと確定。Blender新規ファイルへの取り込み直しで位置一致をユーザー確認（`docs/issues/feat-020-c3d-temporal-filter/investigation.md`）

### 2026-07-01

- **feat-019**: FPS頭部追従カメラのポーズ書き出しスクリプト（ヘッドレス対応）
  - `phase4/fps_camera_pose.py` を新規作成（`camera_pose.py` はコンストレイント駆動 .blend 向けに温存）。FPS風頭部追従カメラの向き（顔の一次視線方向）を各フレームで計算・適用してから `cam.matrix_world` を読み、`blender -b`（ヘッドレス）でも頭部追従した `c2w` を JSON 出力する
  - 背景: 向きを与える `frame_change_post` ハンドラは .blend に保存されず `-b` の別プロセスで発火しないため、位置は追従するが向きが凍結した `c2w` が出ていた（対象 `data/Blender/2D-Lift.blend` で裏取り確定）。同じ計算をスクリプトに内蔵して解消
  - 姿勢計算（Frankfurt平面ベース）: 耳中点→鼻を両目軸に直交化した前方 `f`、`u=f×r0`（頭頂 `Head-Neck` で符号確定）、`b=-f`、`r=u×b`、`rot=Matrix((r,u,b)).transposed()` を `to_euler()`。ボーン位置は評価済み depsgraph（`arm.evaluated_get`）から取得、アンカー回転適用後に `view_layer.update()` で子カメラへ反映
  - 検証（FR-004/FR-005）: カメラ/アーマチュア/アンカーの存在・型、`cam.parent==anchor`、カメラのローカル回転ゼロを起動時にチェック。各フレームで縮退・行列式・直交性・NaN/Inf、および `cam.matrix_world` の位置=両目中点・向き=計算値の整合を検証し、違反時は JSON を書かず `exit(1)`
  - 出力は既存 `camera_pose.py` と同一スキーマ（`frame,c2w,fx,fy,cx,cy,width,height`）。原子的書き出し（一時ファイル→`os.replace`）。CLI: `--camera`（必須）/`--armature`/`--anchor`/`--output`
  - 実行環境は Blender 4.5.5 LTS（`/home/sakagawa/Downloads/apps/blender-4.5.5-linux-x64/blender`）

### 2026-06-25

- **feat-018**: NPZ→C3D変換スクリプト（Blender io_anim_c3d 取り込み対応）
  - `phase4/npz_to_c3d.py` を新規作成。2Dキーポイントを3Dにリフトアップした NPZ（`x3d_world` (F,22,3) world座標メートル、`frame_ids`、`joint_names`）を、Blenderの C3D インポートアドオン `io_anim_c3d` で取り込める C3D に変換する CLI（Blender非依存、NumPy + py-c3d 0.6.0）
  - 座標規約は `render_keypoints.c3d_to_calib`（raw (px,py,pz)mm → (pz,px,py)×0.001 m）と互換。world `(X,Y,Z)` m を C3D raw `(Y,Z,X)×1000` mm で書き出し、読み戻し誤差 6e-8 m
  - 関節は NPZ の22ラベルをそのまま `POINT:LABELS` に書き出し（Halpe26整形はしない）。`MANUFACTURER:SOFTWARE` は未設定（io_anim_c3d のラベル間引きを回避）
  - 各点の residual は座標が有限なら 0.0（有効）、NaN/Inf なら -1.0（無効）
  - C3Dフレーム番号は **1始まり連番（1..F）**。py-c3d 0.6.0 のヘッダ first/last frame が 16bit で、65535超の絶対 `frame_ids`（本データ145599〜）を `set_start_frame` に渡すと読み戻しが破綻するため（実測: first=145595/count=301）。絶対番号はC3Dに保持せず対応をログ出力
  - Blender正立: `POINT:UNITS='mm'`、`POINT:X_SCREEN='+Z'`/`POINT:Y_SCREEN='+Y'`。io_anim_c3d は pose bone のローカル座標 + +Z向きボーンの rest 行列 `B=Rx(+90)` で描画するため、表示鉛直は `Y_SCREEN` で決まる。`+Y` で表示鉛直 = world鉛直 `Z_w`（恒等表示で正立）
  - 安全策: 出力パスは拡張子 `.c3d` 必須・入力NPZと同一パスは拒否。書き出しは一時ファイル→py-c3d読み戻し検証（フレーム数・ラベル一致）→`os.replace` のアトミック確定
  - CLI: `npz_to_c3d.py <npz_path> [--output PATH] [--fps 30.0]`（`allow_abbrev=False`）
  - 新規依存なし（c3d は既に phase4 で使用）。`render_keypoints.py` 非改変
  - テスト: `tests/test_feat018_npz_to_c3d.py` 新規12件（座標ラウンドトリップ・メタデータ・出力パス検証・軸解釈・検証エラー）。T-3 は**実物の io_anim_c3d コード + ボーン rest 行列 + 単位換算**で正立を検証（手計算モデルの落とし穴を排除）
  - Codexレビュー計6サイクル（高: フレーム番号16bit破綻・入力上書き・旧方針残存・world鉛直軸の誤認を解消）。手動テストで Blender 取り込みの正立を確認。**軸設計で2回（`-Y`/`+X`）上下逆を出したが、原因は pose-bone rest 行列の見落とし。実物コード実行＋過去実測の再現で `+Y` を確定**

### 2026-06-14

- **feat-017**: render_keypoints.py 全フレーム対応（連番PNG + MP4）
  - `phase4/render_keypoints.py` を、C3Dの先頭フレーム1枚のみから**全フレーム**（または `--start-frame`/`--end-frame` で指定した範囲、両端含む）の描画に拡張。連番PNG（`frame_<C3Dフレーム番号:06d>.png`）と MP4 を出力
  - `load_c3d_first_frame` を `load_c3d_all_frames`（全フレーム読み込み、`(labels, frames_data, point_rate)` を返す）に置き換え。`point_rate` は `getattr`+`try/except` で安全取得し取得不能時は `0.0`
  - 新規関数 `start_ffmpeg`（`render.py` のffmpegパイプ方式を移植。NVENC→libx264フォールバック。fpsは小数のまま `-r` に渡す）
  - カメラ固定のため背景レンダリング（RGB・深度・α）は**ループ前に1回だけ**計算し全フレームで共有（gsplat呼び出しはフレーム数によらず1回）
  - `--mp4` 時はffmpegをフレームループ前に起動（不在時はPNGも出さず終了コード1）。各フレームをRGB化して `stdin` に書き込み、`try/finally` でプロセスをクリーンアップ。`stdin.write` の `BrokenPipeError`/`OSError` を捕捉してffmpeg途中終了に対応
  - MP4 fps決定: `--mp4-fps`（float、小数保持）＞ C3D rate ＞ 30フォールバック（警告）。29.97/59.94 等の非整数rateでも動画の実時間がずれない
  - CLI変更（破壊的）: 単一PNG用の `--output` を廃止し連番PNG用の `--output-dir`（既定 `./data/keypoints_<カメラ名>/`）に置換。`--start-frame`/`--end-frame`/`--mp4`/`--mp4-fps` を追加。`allow_abbrev=False` で旧 `--output` の前方一致誤マッチを防止（1フレームだけ確認したい場合は `--start-frame N --end-frame N` で代替）
  - 新規依存なし。`render.py` 非改変
  - テスト: `tests/test_feat017_all_frames.py` 新規13件、`tests/test_feat015_render.py` のスタブを `load_c3d_all_frames` 署名・`--output-dir` に追従修正（全99件成功、1件は実データなしでskip）
  - Codexレビュー3サイクルで高1・中6を解消（fpsのfloat保持・point_rate取得の堅牢化・MoSCoW矛盾・ffmpeg不在時の挙動統一・プロセスクリーンアップ）。手動テスト（実機GPU）で全フレームの連番PNG/MP4出力を確認

- **feat-016**: キーポイントのオクルージョン（深度による前後判定）
  - `phase4/render_keypoints.py` を拡張し、3DGSレンダリング背景に人体キーポイント（C3D, Halpe26）の先頭フレーム1枚を点＋ボーンで重ね描き。深度比較で前後関係（オクルージョン）を反映し、手前の3DGSに隠れる点・ボーンを隠蔽
  - `render_image` に `return_depth` 引数を追加（既定 False で feat-015 と同一挙動の後方互換）。True 時は `render_mode="RGB+ED"` で `(bgr, depth_map, alpha_map)` を返す
  - 新規関数: `load_c3d_first_frame`（先頭フレームのみ）/`c3d_to_calib`（(px,py,pz)mm→(pz,px,py)m）/`extract_halpe26`（residual・NaNで有効判定）/`project_keypoints`（歪みなし投影）/`compute_keypoint_depth`/`compute_visibility`/`draw_overlay`
  - `compute_visibility` は valid→深度有効性（finite かつ >near_plane の背面ガード）→画像外→α→深度比較の順で判定。α判定を深度比較より先に置き低α画素の不安定な深度を回避。背景判定はαマップ（accumulation, 内部閾値0.5）で行う
  - ボーンは線分を `BONE_SAMPLES=24` 分割して部分隠蔽（障害物を横切るボーンが途中で切れる）。色分けは被験者の解剖学的左右（右=赤/左=青/体幹・顔=緑）、点=黄
  - CLI: `c3d_path` を必須位置引数として追加（feat-015 の旧2引数CLIは意図的に廃止）。`--no-occlusion`（深度経路を通さず全点手前描画）/`--occlusion-margin`（既定0.05m）を追加
  - 新規依存なし（`c3d>=0.6.0` は導入済み）。`render.py` 非改変
  - テスト: `tests/test_feat016_keypoints.py` 新規23件、`tests/test_feat015_render.py` の main系3テストを新CLI・新スタブ署名に更新（全86件成功）
  - 手動テスト（実機GPU）でキーポイントの位置・姿勢の妥当性とオクルージョンの効果を目視確認

- **feat-015**: ピンホール3DGSレンダリング（PNG出力、GT比較）
  - `phase4/render_keypoints.py` を3DGSレンダリングのみに作り直し（中止した feat-013 のキーポイント重ね描き・C3D・MP4・dry-run・フレーム範囲機能を全削除）
  - `render_image` を追加（gsplat ピンホール古典経路。`render.py` の `render_frame` と同一の `camera_model="pinhole"`/`with_ut=False`/`packed=True`、歪み・UT・深度なし）
  - `main(argv=None)` を「PLY+TOML+カメラ → PNG 1枚」に書き直し。`--camera`/`--near-plane`（既定0.1）/`--output`/`--background` を提供
  - viewmat は TOML から直接構成（`[[R, t],[0,0,0,1]]`）。主点ずれも TOML の K をそのまま反映
  - `--near-plane` でカメラ至近の floater を除去（`0.01` の黒い靄 → `0.5` で病室が鮮明、実機で目視確認）
  - PNG保存は `cv2.imwrite` の `False` 返却（権限・エンコード失敗）と `cv2.error` 送出（不正な拡張子等、OpenCV 4.13.0 で確認）の両系統を扱い、失敗時は終了コード1
  - 旧テスト `tests/test_feat013_render_keypoints.py` を削除し、`tests/test_feat015_render.py` を新規作成（13件、全成功）
  - 手動テスト（実機GPU）でカメラ位置・向き・構図がGTと一致、floater除去効果を確認。GTより左右視野がわずかに狭いが、ピンホール（歪み再現はスコープ外）に起因する仕様内の差として完了

### 2026-06-12

- **feat-012**: camera_pose.py カメラ名・出力先のCLIオプション化
  - `--camera`（必須）でカメラオブジェクト名、`--output`（任意、デフォルト `data/<カメラ名>_poses.json`）で出力先を指定可能に（`blender ... --python camera_pose.py -- --camera <名前>` 形式）
  - カメラがシーンに不在・非カメラ型・フレーム範囲不正の場合はエラー終了（シーン内カメラ一覧を stderr に表示）
  - KIRIモディファイヤの一時無効化を try/finally 化し、元の表示状態に復元するよう修正
  - テスト追加: `tests/test_feat012_camera_pose_args.py`（8件、全成功）

### 2026-06-07

- **feat-011**: visualize_points_2d.py 基準点番号ラベル表示オプション
  - `--label` オプションで各基準点の近傍に番号（ObjectName の最後の数字列、例: `基準_01` → `01`）を緑色・黒縁取りで描画
  - 画像端でははみ出さない位置にラベルをクランプ
  - 未指定時は従来と完全同一の動作（後方互換）
  - テスト追加: `tests/test_feat011_point_labels.py`（10件、全成功）

### 2026-04-28

- **feat-010**: 2D座標を静止画上にプロットして可視化（`phase0/visualize_points_2d.py`）
  - `points_2d.csv` の入力ミスを目視確認するための新規スクリプト
  - config.yaml に `image_<camera_name>` キーで画像パスを記述、対象カメラの2D点を元画像に重ねて描画
  - `<入力画像>_annotated.<拡張子>` として同ディレクトリに保存
- **bug-001**: visualize_points_2d.py のパス解決を既存スクリプトと統一
  - `points_2d` および `image_<camera_name>` のパスを config ファイルのあるディレクトリ基準で解決するよう修正

### 2026-03-23

- **feat-009**: 三角測量による外部パラメータ検証（`phase0/verify_triangulation.py`）
  - 推定結果TOMLと2D観測データから、カメラペアごとに三角測量で3D座標を復元
  - 既知3D基準点座標との差（ユークリッド距離）でカメラパラメータの妥当性を検証
  - カメラペア別・カメラ別のサマリー表示

- **feat-008**: estimate_camera_params.py 複数カメラ一括推定
  - `target_camera` にカンマ区切りで複数カメラを指定可能に（K既知モードのみ）
  - `--output` オプションで推定結果を1つのTOMLファイルにまとめて出力
  - TOML出力を `_format_toml_section` 共通関数化（標準出力とファイル出力の数値精度を統一）
  - 通常モード（K未知）で複数カメラ指定時のエラーチェックを追加

### 2026-03-21

- **feat-007**: render.py MP4ファイル保存機能
  - `--mp4` オプションでPNG連番の代わりにMP4動画として出力
  - NVENCが利用可能ならハードウェアエンコード、利用不可なら libx264 にフォールバック
  - `--mp4-fps` でフレームレート指定（デフォルト30fps）

- **feat-006**: render.py ドライランモード
  - `--dry-run` オプションでPNG保存をスキップし、レンダリング性能を計測可能に
  - 通常モード・dry-run両方で処理時間を表示

- **feat-005**: render.py フレーム範囲指定オプション
  - `--start-frame` / `--end-frame` でレンダリングするフレーム番号の範囲を指定可能に
  - 未指定時は全フレーム（従来動作）

- **feat-004**: gsplatバッチレンダリングパイプライン（`phase4/render.py`）
  - PLYファイルとカメラポーズJSONを受け取り、gsplat（CUDA）でフレームごとにPNG画像を出力
  - Blender→OpenCV座標系変換、PLY属性の活性化関数変換（sigmoid, exp, normalize）
  - `--rotate-z90` オプション: Blenderアドオン旧バージョンのバグによるZ軸90度ずれを補正
  - `--background` オプション: 背景色指定

### 2026-03-20

- **feat-001**: 内部パラメータ既知での外部パラメータ推定ツール `estimate_extrinsic.py` を新規作成（Stage 1）
  - Calib_scene.toml形式のTOMLファイルから内部パラメータを読み込み、R, tのみを推定
  - solvePnPRansac + solvePnP(ITERATIVE) の二段構えで外れ値検出・精密化
  - 依存関係に `tomli` を追加

- **feat-002**: `estimate_camera_params.py` に広角レンズ用8係数歪みモデルを追加
  - `--wide` オプションで8係数（k1, k2, p1, p2, k3, k4, k5, k6）の歪みモデルを使用可能に
  - TOML/CSV出力の8係数対応、solvePnP初期値推定のエラーハンドリング追加

- **feat-003**: `estimate_extrinsic.py` を `estimate_camera_params.py` に統合（Stage 2）
  - `--intrinsic-toml` オプションでK既知モード（R, tのみ推定）を追加
  - 重複関数を `common.py` に切り出し
  - `estimate_extrinsic.py` を削除

