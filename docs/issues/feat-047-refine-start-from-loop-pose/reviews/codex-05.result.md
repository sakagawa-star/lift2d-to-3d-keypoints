# codex-05 レビュー結果

- 日付: 2026-12-04
- 対象: `docs/issues/feat-047-refine-start-from-loop-pose/design.md`（実装中に判明した設計漏れの修正: §2.1・§6.2・§7）
- ストリーム: rev-lift2d-feat-047
- フェーズ: 反復（実装中断後の設計修正の確認。codex-03/04 と同じ会話）
- 指摘数: 高 0 / 中 1 / 低 0
- トークン実測: 累積 total 1,243,498（input 1,239,473、cached 1,135,744、output 4,025、reasoning 1,258）
- rollout: `~/.codex/sessions/2026/12/04/rollout-2026-12-04T12-30-12-01a23f1a-38af-7ef0-95be-14a13fc55b25.jsonl`

## 経緯

実装担当（Sonnet サブエージェント）が、`tests/test_feat042_config_yaml.py` の `process_camera` の差し替え用関数が旧シグネチャのため `test_12_backward_compat[refine]`・`test_13a_refine_main` が失敗すると報告して中断した。design.md に差し替え用関数の引数追加を足し、妥当性と同様の漏れの有無を確認依頼した。

## 判定・指摘

- 差し替え用関数の引数追加: 妥当（§2.1・§6.2・ADR も整合）
- 重要度: 中 — `test_12_backward_compat[refine]` は差し替え用関数を使わず、引数解析結果の辞書全体を比較する。`EXPECTED_DEFAULTS["refine"]`（380 行目）に `"init_pose_from_toml": False` が無いため失敗が残る（Codex が対象テストを実行して AssertionError を確認）。修正案: 期待値の追加を §2.1・§6.2 に追記し、TypeError の対象を `test_13a_refine_main` に訂正する
- `process_camera` の差し替えはこの 1 か所だけ、`decide_acceptance` の差し替えは無し。その他の直接呼び出しは既定値で互換

**対応**: design.md §6.2 を 2 項目に分け（差し替え用関数は `test_13a_refine_main` 用、`EXPECTED_DEFAULTS["refine"]` に既定値追加は `test_12_backward_compat[refine]` 用）、§2.1 の表にも追記した。
