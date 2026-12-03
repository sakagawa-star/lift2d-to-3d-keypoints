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
