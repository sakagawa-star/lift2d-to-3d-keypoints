# codex-01 レビュー結果

- 日付: 2026-11-26
- 対象: docs/issues/feat-046-estimate-wizard-split/requirements.md、design.md（経緯 README.md）
- ストリーム: rev-lift2d-feat-046
- フェーズ: 反復（初回。依頼文に「致命的な点のみ」とリンク検査の指摘は不要の前提）
- 指摘数: 高 1 / 中 2 / 低 0
- トークン: total_tokens 250,396（input 248,141、cached 204,800、output 2,255）。~/.codex/sessions/2026/11/26/rollout-2026-11-26T17-08-46-01a216e6-60ae-70e1-8881-c676a608e098.jsonl

## 指摘

1. **高** job.yaml の書き込み中に中断すると、不完全な job.yaml が残り、後半が「入力済み」と判定して再開できない。修正案: 一時ファイルに書き終えてから原子的に公開。中断を注入して再開できることを確認
2. **中** ツール実行中に切断して復旧案内を失うと、後半を起動し直しても通常の 3 コマンドしか出ず、既存出力の検査で止まる。修正案: 再起動時に実行段階を復元し、途中まで実行した作業には復旧コマンドを案内
3. **中** 同じ作業フォルダで後半が二重に動くと、確認した入力と推定に使う入力が食い違う。修正案: 作業フォルダ単位の排他を job.yaml の確認前に取得し、後半の終了まで保持

## 対応

1. design §4.4.2: job.yaml を .job.yaml.tmp に書いてから os.replace。requirements FR-002 に明記、受け入れ基準 6、テスト No.11
2. design §4.4.1 `print_progress_and_next`: 出力の有無（photo_info.yaml、前処理の 3 出力、out/{camera}_final.toml）から段階を判定し、feat-045 の `_print_recovery` で続きのコマンドを表示（推定まで済んでいればその旨）。requirements FR-002 受け入れ基準 4、テスト No.5・5b、実データ確認 3
3. design §4.4 手順 3b: `fcntl.flock` で .wizard_step2.lock を排他（取れなければ終了コード 1）。requirements FR-002 受け入れ基準 5、テスト No.10
