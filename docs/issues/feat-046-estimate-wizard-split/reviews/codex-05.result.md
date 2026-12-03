# codex-05 レビュー結果

- 日付: 2026-11-26
- 対象: docs/issues/feat-046-estimate-wizard-split/requirements.md、design.md
- ストリーム: rev-lift2d-feat-046
- フェーズ: ゲート指摘の解消確認（codex-04 と同じ会話。/new なし）
- 指摘数: 高 1 / 中 0 / 低 0（codex-04 の 3 件のうち 2 件解消、1 件未解消）
- トークン: total_tokens 531,101（input 526,615、cached 432,000、output 4,486。累積）。~/.codex/sessions/2026/11/26/rollout-2026-11-26T17-14-27-01a216eb-95dc-7562-9926-256d5cae4eee.jsonl

## 判定

1. **未解消（高）** job.yaml 公開直後の中断案内 — §4.4.2 が main2 で参照する p は _step2 のローカル変数。現行の表示が使う state["job_yaml"] も公開直後は未設定。main2 で state["job"] / "job.yaml" を求め、同じパスを公開判定と manual_commands に使うと明記する
2. **解消** 作業フォルダのファイル構成
3. **解消** 確認画像と推定入力の食い違い

## 対応

1. design §4.4.2 を「main2 の中で job_yaml = state["job"] / "job.yaml" を求め、公開判定と manual_commands の両方にそれを使う。state["job_yaml"] は使わない。ロックは表示が終わるまで閉じない」と明記
