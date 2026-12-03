# codex-04 レビュー結果

- 日付: 2026-11-26
- 対象: docs/issues/feat-046-estimate-wizard-split/requirements.md、design.md
- ストリーム: rev-lift2d-feat-046
- フェーズ: 全文ゲート（/new 実施後。前提: リンク検査・実行中の切断の自動判定を足す指摘は不要）
- 指摘数: 高 2 / 中 1 / 低 0
- トークン: total_tokens 282,683（input 279,466、cached 203,008、output 3,217）。~/.codex/sessions/2026/11/26/rollout-2026-11-26T17-14-27-01a216eb-95dc-7562-9926-256d5cae4eee.jsonl

## 指摘

1. **高** os.replace で job.yaml を公開した後、yaml_done を立てる前に Ctrl+C が入ると、「後半をもう一度実行すれば続けられる」と表示するが、再実行は job.yaml があるため止まる。手動の 3 コマンドも出ない。修正案: 中断時の分岐を job.yaml の公開済みかどうかで判定。公開直後の中断のテストを追加
2. **高** FR-002 受け入れ基準 1（feat-045 と同じファイル）とテスト No.2（wizard_step1.yaml・.wizard_step2.lock が追加で残る）が一致しない
3. **中** 前半の記録の original が別の画像を指すと、確認画像と job.yaml の画像が食い違う。修正案: original が作業フォルダの所定の原本コピーと一致することを受理条件に加える

## 対応

1. design §4.4.2: main2 の中断時の分岐を os.path.lexists(job.yaml) で判定。テスト No.11b
2. requirements FR-002 受け入れ基準 1 に「前半の記録と後半の排他用のファイル」を明記
3. design §4.2 load_step1_record の受理条件に「original が作業フォルダ/original{拡張子} と一致」を追加。テスト No.6b
