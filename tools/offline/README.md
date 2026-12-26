# オフライン設計・検証スクリプト

Fusion を使わずに、OpenCascade (OCP) で同じ形状を作って検証するためのスクリプト。Fusion スクリプトと同じ `recipe` (操作列) を実行する。

作業時のパスがそのまま入っている (`/home/claude/scripts`、`/home/claude/work`、`/home/claude/dl`、`/mnt/user-data/...`)。別の環境で動かすときは各ファイル冒頭のパスを書き換えること。

## 環境

```
pip install cadquery-ocp==8.0.1.1 trimesh embreex python-fcl pillow numpy scipy
```

入力:

- `dl/yubi-hw/` — https://github.com/Toyota/yubi-hw (commit dd8bd13)
- `dl/openarm_cad/OpenArm_2.0.STEP` — OpenArm 2.0 の CAD (enactic/openarm_hardware の README にあるリンク先)

## 実行順

| スクリプト | 内容 |
|---|---|
| `cache_yubi.py` | YUBI のアセンブリ STEP を部品ごとの BREP に分解 (`work/yubi_cache`) |
| `extract_oa.py` | OpenArm_2.0.STEP から手首まわり (J3-J5, J6, J7, エンドエフェクタ) を抜き出す (`work/oa_cache`) |
| `recipe.py` | **設計の定義**。パラメータ `P` と 3 部品の操作列 |
| `build_ocp.py` | 操作列を実行し、設計フレーム D でアセンブリを組む (`work/dmD`) |
| `verify.py` | 干渉、カメラ視野、手首スイープの各関数 |
| `verify_all.py` | 上の 3 つを通しで実行 (J6 の端を 1° 刻み)。数十分かかる |
| `verify_quick.py` | LINK_J7 の外形を変えたときの再確認 (干渉 + LINK 単体のスイープ) |
| `check_left.py` | 左腕 2 構成のはめあいとカメラ視野 |
| `export_inputs.py` | Fusion スクリプトの入力 `src/*.step` を書き出す |
| `export_recipe.py` | `src/recipe.json` (各操作後の参照体積つき) と `src/REF_new_parts_offline.step` を書き出す |
| `check_fusion.py` | Fusion が書き出した STEP / STL と `work/dmD` を比較 |
| `link_study.py`, `link_study2.py` | LINK_J7 の外形候補ごとの手首スイープ |

`cadlib.py` は OCP のヘルパ、`rc.py` は embree を使った魚眼レイキャスタ。

`exploration/` は設計途中の調査用スクリプト (穴位置の計測、取付向きの比較図、初期案など)。現在の設計には使っていないが記録として残している。
