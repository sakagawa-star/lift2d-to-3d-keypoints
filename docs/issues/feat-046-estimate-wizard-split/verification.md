# feat-046 実データ確認結果（design §6.4）

実施: 2026-11-26、gtune2（RTX 5060 Ti）。作業フォルダ `phase4/data/EIL/feat046-check`（実行前に存在しないことを確認）。

## 比較元の SHA-256 照合（feat-045 design.md §6.3 の表）

実行前に `sha256sum` で 5 ファイルとも表の値と一致（feat044_images/…png、feat044_init.toml、feat044_points_2d.csv、feat044_out/…_loop.toml、…_final.toml）。

## 実行コマンド

```bash
printf '%s\n' phase4/data/10F/s25_original/20261124_152436.jpg feat046-check s25_20261124_152436 \
| uv run --project phase4 python phase4/estimate_wizard_step1.py          # step1 exit=0

printf '%s\n' feat046-check phase0/data/points_2d_10F.csv phase0/data/kijunten_locations_10F.csv y \
  phase4/data/10F/point_cloud.ply y \
| TORCH_CUDA_ARCH_LIST="9.0+PTX" uv run --project phase4 python phase4/estimate_wizard_step2.py   # step2 exit=0
```

## 確認 1: 終了コードと前半の表示

- 前半の終了コード 0、後半の終了コード 0（3 ツールとも完了、重ね合わせ評価 判定=合格）
- 前半の出力に「前半が終わりました」、後半の起動コマンド（`TORCH_CUDA_ARCH_LIST="9.0+PTX" uv run --project … estimate_wizard_step2.py`）、「作業フォルダの名前 feat046-check を答えます」が表示された

## 確認 2: cmp（すべて一致、終了 0）

| 比較 | cmp |
|---|---|
| job/original.jpg と元の jpg | 0 |
| job/points_2d_original.csv と phase0/data/points_2d_10F.csv | 0 |
| job/points_3d.csv と phase0/data/kijunten_locations_10F.csv | 0 |
| job/point_cloud.ply と phase4/data/10F/point_cloud.ply | 0 |
| job/images/s25_20261124_152436.png と feat044_images の同名 | 0 |
| job/init.toml と feat044_init.toml | 0 |
| job/points_2d.csv と feat044_points_2d.csv | 0 |
| job/out/…_loop.toml と feat044_out の同名 | 0 |
| job/out/…_final.toml と feat044_out の同名 | 0 |

出力 5 ファイルの SHA-256 も §6.3 の表の値と一致。作業フォルダの中身: `.wizard_step2.lock`、`crop_area.png`、`images`、`init.toml`、`job.yaml`、`original.jpg`、`out`、`photo_info.yaml`、`point_cloud.ply`、`points_2d.csv`、`points_2d_original.csv`、`points_3d.csv`、`points_check.png`、`wizard_step1.yaml`。

## 確認 3: 後半の再実行

`printf 'feat046-check\n' | uv run --project phase4 python phase4/estimate_wizard_step2.py` → 終了コード 1。「この作業フォルダは後半の入力が済んでいます（共用設定YAML: …/job.yaml）」、手で実行する 3 コマンド、「既に実行した工程の出力がある場合は…」を表示。基準点の質問はされなかった。
