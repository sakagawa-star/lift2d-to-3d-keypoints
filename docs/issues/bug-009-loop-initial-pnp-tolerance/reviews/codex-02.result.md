# codex-02 レビュー結果

- 日付: 2026-12-04
- 対象: `docs/issues/bug-009-loop-initial-pnp-tolerance/investigation.md`、`README.md`、`docs/issues/feat-041-intrinsic-loop-render-match/requirements.md`、`design.md`
- ストリーム: rev-lift2d-bug-009
- フェーズ: ゲート（`/new` で会話をクリアしてから全文・全基準で確認）
- 指摘数: 高 2 / 中 0 / 低 0
- トークン実測: total 475,844（input 473,684、cached 376,576、output 2,160、reasoning 490）
- rollout: `~/.codex/sessions/2026/12/04/rollout-2026-12-04T15-23-11-01a23fb8-96c5-7f00-8c76-e7a129cf2a00.jsonl`

## 指摘

### 1. 重要度: 高 — 最終精緻化の開始方法が文書間で矛盾

feat-041 design.md §4.2.6 の呼び出しコマンドに `--init-pose-from-toml` が無い。この手順では手動点 PnP を再実行することになり、requirements.md FR-006 の feat-047 注記、および本件の「最終精緻化では手動点 PnP を行わない」という前提と矛盾する（既存の記述だが全文整合性確認で検出）。

修正提案: §4.2.6 に同オプションを反映するか、feat-047 の設計が優先することを明記する。

**対応**: feat-047 の完了処理での反映漏れ（feat-047 design.md §8 の更新対象に feat-041 design.md が入っていなかった）。§4.2.6 のコマンドに `"--init-pose-from-toml"` を追加し、feat-047 の動作（開始姿勢、前提条件、手動点警告の転記）と追記の経緯を注記した。investigation.md の §1.3 変更対象ファイル 6 と「修正が設計書に沿っているか」に、文書だけの訂正として記録した。

### 2. 重要度: 高 — テスト表へのセクション参照が存在しない

investigation.md の 3 か所が「design.md §6 テスト表の 19」を参照しているが、§6 はインターフェース定義で、テスト表は §8 にある（REVIEW_CRITERIA.md §1.10）。

修正提案: 3 か所とも「§8 テスト表の 19」に訂正する。

**対応**: 3 か所とも「§8 テスト表の 19」に訂正した。
