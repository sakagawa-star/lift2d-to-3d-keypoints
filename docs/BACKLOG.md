# BACKLOG

## 案件一覧

| ID | タイプ | タイトル | ステータス |
|----|--------|---------|-----------|
| feat-001 | 機能追加 | 内部パラメータ既知での外部パラメータ推定（Stage 1） | Closed |
| feat-002 | 機能追加 | estimate_camera_params.py 広角レンズ対応 | Closed |
| feat-003 | 機能追加 | estimate_extrinsic.py を estimate_camera_params.py に統合（Stage 2） | Closed |
| feat-004 | 機能追加 | gsplatバッチレンダリングパイプライン | Closed |
| feat-005 | 機能追加 | render.py フレーム範囲指定オプション | Closed |
| feat-006 | 機能追加 | render.py ドライランモード | Closed |
| feat-007 | 機能追加 | render.py MP4ファイル保存機能 | Closed |
| feat-008 | 機能追加 | estimate_camera_params.py 複数カメラ一括推定 | Closed |
| feat-009 | 機能追加 | 三角測量による外部パラメータ検証 | Closed |
| feat-010 | 機能追加 | 2D座標を静止画上にプロットして可視化 | Closed |
| bug-001 | 不具合 | visualize_points_2d.py のパス解決が既存スクリプトと不整合 | Closed |
| feat-011 | 機能追加 | visualize_points_2d.py 基準点番号ラベル表示オプション | Closed |
| feat-012 | 機能追加 | camera_pose.py カメラ名・出力先のCLIオプション化 | Closed |
| feat-013 | 機能追加 | 3DGSレンダリング画像への3Dキーポイント重ね描き | Cancelled（feat-015/016 に作り直し） |
| feat-014 | 機能追加 | ピンホール3DGSレンダリング（PNG出力、GT比較） | Cancelled（feat-015 に作り直し） |
| feat-015 | 機能追加 | ピンホール3DGSレンダリング（PNG出力、GT比較） | Closed |
| feat-016 | 機能追加 | キーポイントのオクルージョン（深度による前後判定） | Closed |
| feat-017 | 機能追加 | render_keypoints.py 全フレーム対応（連番PNG + MP4） | Closed |
| feat-018 | 機能追加 | NPZ→C3D変換スクリプト（Blender io_anim_c3d 取り込み対応） | Closed |
| feat-019 | 機能追加 | FPS頭部追従カメラのポーズ書き出しスクリプト（ヘッドレス対応） | Closed |
| feat-020 | 機能追加 | C3Dキーポイントの時間方向平滑化スクリプト | Closed |
| feat-021 | 機能追加 | render_keypoints.py 欠損マーカー許容（22点C3D対応） | Closed |
| feat-022 | 機能追加 | render_keypoints.py --no-png オプション（MP4のみ出力） | Closed |
| feat-023 | 機能追加 | estimate_camera_params.py 接線歪みゼロ固定オプション（--zero-tangent） | Closed |
| bug-002 | 不具合 | fps_camera_pose.py デフォルトアーマチュア名変更にテスト・ドキュメント未追随 | Closed |
| feat-024 | 機能追加 | render_keypoints.py 歪みモデル対応レンダリング（GT比較用） | Closed |
| feat-025 | 機能追加 | estimate_camera_params.py 推定パラメータの範囲チェック（警告出力） | Closed |
| bug-003 | 不具合 | estimate_camera_params.py 通常モードの入力・収束ガード不足 | Closed |
| bug-004 | 不具合 | estimate_camera_params.py Codex コードレビュー（方式2）と指摘対応 | Closed |
| feat-026 | 機能追加 | レンダリング＋自動マッチングによる外部パラメータ自動リファイン | Closed |
| update-001 | ドキュメント更新 | 開発ドキュメントテンプレート改訂の取り込み（update-XXXフロー導入） | Closed |
| update-002 | ドキュメント更新 | 「予測→実行→照合」プロトコルの開発ルール組み込み | Closed |
| feat-027 | 機能追加 | NPZ直読みによる一人称視点動画一括生成（Blender廃止。複数GPU並列は後続案件に分割） | Closed |
| feat-028 | 機能追加 | NPZキーポイントの時間方向平滑化スクリプト（feat-027の前段） | Closed |
| feat-029 | 機能追加 | render_fps_video.py の YAML 設定ファイル読み込み（長いCLIの省力化） | Closed |
| feat-030 | 機能追加 | render_fps_video.py のチャンク並列レンダリング（feat-027 旧FR-006 の後続。単一/複数GPU対応の `--gpus`） | Closed |
| feat-031 | 機能追加 | render_fps_video.py レンダリング情報テキストの自動保存（`<MP4名>_info.txt`） | Closed |
| feat-032 | 機能追加 | render_keypoints.py の NPZ 入力対応（拡張子判別、C3D と併存） | Closed |
| feat-033 | 機能追加 | render_keypoints.py の YAML 設定ファイル読み込み（--config、feat-029 の展開） | Closed |
| feat-034 | 機能追加 | render_keypoints.py FPSカメラ視錐台ワイヤフレームの重ね描き（オクルージョン考慮） | Closed |
| feat-035 | 機能追加 | 8台多視点同時外部パラメータ調整（MASt3Rクロスカメラ + 3DGSアンカーのバンドル調整。初期ポーズは全台手動+feat-026 経路） | Closed |
| update-003 | ドキュメント更新 | Codexレビューの Herdr 対話方式への移行（テンプレート改訂の取り込み） | Closed |
| feat-036 | 機能追加 | render_keypoints.py ボーン線の太さ変更（2→20px、視錐台ワイヤフレームは2pxのまま据え置き） | Closed |
| feat-037 | 機能追加 | render_keypoints.py 複数人の3Dキーポイント重ね描き（1人1 C3D、P番号ラベル、奥の人物から描画） | Closed |
| bug-005 | 不具合 | render_keypoints.py が座標 (0,0,0) の欠損マーカー（Pose2Sim 出力C3D）を有効点として描画する | Closed |
| feat-038 | 機能追加 | render_keypoints.py 複数人全員のFPS視錐台の同時描画（--fps-person all） | Closed |
| feat-039 | 機能追加 | C3D → NPZ 変換スクリプト（render_fps_video.py で C3D 由来のキーポイントを使うため） | Closed |
| feat-040 | 機能追加 | render_fps_video.py のフレーム範囲指定（start_frame / end_frame） | Closed |
| feat-041 | 機能追加 | レンダ＋マッチング反復による内部パラメータ（K・歪み）と外部パラメータの同時推定（スマートフォン静止画用） | Closed |
| bug-006 | 不具合 | estimate_intrinsics_loop.py の最終精緻化の一時ファイル（{camera}_final.toml.tmp）が入力 TOML を上書きし得る | Closed |
| feat-042 | 機能追加 | 精緻化ツール 3 本（refine_extrinsics.py / adjust_extrinsics_multiview.py / estimate_intrinsics_loop.py）の設定 YAML（--config）対応 | Closed |
| bug-007 | 不具合 | estimate_intrinsics_loop.py の最終精緻化（cwd=ROOT の subprocess）で相対パスの基準がずれる | Closed |
| feat-044 | 機能追加 | 前処理の Exif 依存の整理（35mm 換算焦点距離を写真情報ファイルに分離し extract_photo_info.py で Exif から書き出す、--expect-model / --expect-focal-mm を削除） | Closed |
| feat-045 | 機能追加 | スマートフォン静止画のカメラパラメータ推定ウィザード（CLI。2D 点を打てる範囲の画像の書き出し、2D・3D 基準点の名前照合とプロット確認、入力のコピー、共用 YAML の作成、書き出し→前処理→推定の実行） | Closed |
| feat-046 | 機能追加 | 推定ウィザードを前半（範囲画像まで）と後半（基準点の確認〜推定）の 2 本に分ける（点打ち中に通信が切れても作業を失わないように） | Closed |
| feat-043 | 機能追加 | スマートフォン静止画の前処理（prepare_phone_photo.py）と推定（estimate_intrinsics_loop.py）で 1 つの設定 YAML を共用（CLI・YAML・ツール間で名前を統一） | Closed |
| bug-008 | 不具合 | スマートフォン静止画の前処理が 4:3 の原本を前提にしており、ほかの縦横比（16:9・フル）で初期焦点距離を誤る（16:9 の原本で手動点 PnP が失敗） | Closed |
| feat-047 | 機能追加 | 最終精緻化（refine_extrinsics.py）をループ結果の姿勢から始める（--init-pose-from-toml。前提条件の比較相手も同じ姿勢にし、手動点との食い違いは警告だけにする） | Closed |
| bug-009 | 不具合 | 推定ループ（estimate_intrinsics_loop.py）の最初の手動点 PnP が、K 既知用の許容幅 8 px の RANSAC を使うため、初期焦点距離が数 % ずれただけで失敗する（全点で解くように変更） | Closed |

## ステータス凡例

- **Open**: 起票済み・未着手
- **In Progress**: 調査・実装中
- **Review**: レビュー中
- **On Hold**: 一時中止（凍結）。再開する場合も、そのまま中止する場合もある。On Hold にする際は、本表のステータス欄に「On Hold（理由・再開点の要約）」を括弧書きで記録し、案件フォルダの README.md のステータスも On Hold に更新して日付・理由・再開点を記録する（README.md が未作成の案件では、概要と現在のステータスを記した README.md を作成して記録する）
- **Closed**: 完了
- **Cancelled**: 取りやめ・破棄（ドキュメントは履歴として残す）
