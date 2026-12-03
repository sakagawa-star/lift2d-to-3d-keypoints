"""feat-046: 推定ウィザードの後半（基準点の確認 → PLY → コピーと共用設定YAML → 書き出し・前処理・推定）。

実行方法（プロジェクトルートで。推定に GPU を使うため環境変数を付ける）:
    TORCH_CUDA_ARCH_LIST="9.0+PTX" uv run --project phase4 python phase4/estimate_wizard_step2.py
終了コード: 0=成功（または実行前に n を選んだ）、1=ツールの失敗・ファイル操作の失敗・中断・
共用設定YAMLが既にある、2=引数エラー
設計根拠: docs/issues/feat-046-estimate-wizard-split/design.md
"""
import sys

from estimate_wizard import main2

if __name__ == "__main__":
    sys.exit(main2())
