# yubi-dm4310-openarm

Toyota の [YUBI グリッパー](https://github.com/Toyota/yubi-hw) を、Dynamixel XM430-W350-R の代わりに **DAMIAO DM-J4310-2EC V1.1** で駆動し、**OpenArm 2.0 の手首 (J7) に直接取り付ける**ための派生設計。

カメラ、UPPER PLATE、指、指ギアは無変更。手首カメラから見える形状が元の YUBI と変わらないことを優先している (YUBI で集めたデータで学習した policy の入力を変えないため)。

![assembly](out/view_assy_iso.png)

| 上から | ギア列 (UPPER PLATE と LINK を非表示) |
|---|---|
| ![top](out/view_assy_top.png) | ![geartrain](out/view_geartrain_top.png) |

## 何を変えたか

| | 元の YUBI | この設計 |
|---|---|---|
| モータ | Dynamixel XM430-W350-R (CASE 下、R 指軸に直結) | DM-J4310-2EC V1.1 (CASE 下、R 指軸の約 30 mm 後方) |
| 伝達 | GEAR SHAFT 直結 | 指ギアと同じ平歯車 GEAKB1.0-30 を 1 枚追加 (1:1) |
| 取付 | フランジ経由 | LINK_J7 を OpenArm 純正 `end-efector_J7_joint_B` の溝に純正ボルト 3 本で直付け |
| カメラ・UPPER PLATE・指・指ギア | — | 無変更 |

新規部品は 3 点。

| 部品 | 製法 | 内容 |
|---|---|---|
| `CASE_DM4310` | 3D プリント | 元の CASE + モータハウジング |
| `MOTOR HUB_DM4310` | アルミ切削 | ロータ → Ø8 軸 (追加ギア) |
| `LINK_J7` | アルミ切削 t6.5 | まっすぐなタング + 円板。J7 とモータ / CASE をつなぐ |

## 検証の要点

- **カメラ視野**: 魚眼 FOV 200°、指開き 0〜39° の 5 姿勢で、元の YUBI との差は 3,180,800 画素中 23 画素 (0.00072 %)。差は R 指軸の先端だけで、モータ・CASE 追加部・LINK・アームは写らない。左腕でも同じ。
- **干渉**: 想定外なし。
- **手首の可動域** (J6 ±45°、J7 ±90°): 純正グリッパーより近づく姿勢はない。純正が CAD 上でカバーに当たる J6 = −45°、J7 = ±90° では同じく当たる。
- **Fusion の形状 = 検証した形状**: 対称差 0.000 mm³。

実機での強度、プリント公差、実カメラ画像での比較はしていない。詳細は [docs/VERIFICATION.md](docs/VERIFICATION.md)。

## 使うときの注意

- 指軸は J7 軸から 98.5 mm (純正グリッパーは 68 mm)。指先が約 34 mm 先に出るので URDF / TCP オフセットの更新が必要。
- モータの回転方向は R 指と逆、L 指と同じ。
- CASE は長ボルト 4 本で挟んで締める。PETG か CF 入りを推奨。
- 左腕には同じ部品がそのまま付く。左右対称にしたい場合は `CASE_DM4310_L` / `LINK_J7_L`。

## ドキュメント

- [docs/ORDER_LIST.md](docs/ORDER_LIST.md) — 既存の YUBI と OpenArm を持っている場合の追加発注リスト ([CSV](docs/order_misumi.csv))
- [docs/QUOTES.md](docs/QUOTES.md) — 製作部品の見積もり (JLCCNC / JLC3DP、2026-12-26)
- [docs/ASSEMBLY.md](docs/ASSEMBLY.md) — 組立手順と締結一覧 ([動画](docs/fastening.mp4))
- [docs/DESIGN.md](docs/DESIGN.md) — 座標系、寸法、インターフェース、各部品の穴位置
- [docs/VERIFICATION.md](docs/VERIFICATION.md) — 検証方法と結果

## フォルダ

| パス | 内容 |
|---|---|
| `out/` | Fusion からの出力。`YUBI_Gripper_DM-J4310_OpenArm2.f3d`、アセンブリ STEP、各部品の STEP / STL (左腕用ミラー版を含む)、ビュー画像、`fusion_log.txt` |
| `src/` | Fusion スクリプトの入力。無変更の YUBI 部品、追加の規格品、モータ、OpenArm 手首の参照形状、元の CASE、`recipe.json` (新規部品の操作列と寸法) |
| `scripts/yubi_dm_build/` | Fusion スクリプト。実行のたびに新規ドキュメントを作り、3 部品をタイムラインフィーチャとして作成、干渉解析、`out/` への書き出しまで行う |
| `tools/offline/` | OpenCascade (OCP) でのオフライン設計・検証スクリプト |
| `docs/` | 上記ドキュメント、検証ログ、画像 |

### Fusion で作り直す

1. このリポジトリを clone する。
2. Fusion の UTILITIES > ADD-INS > Scripts and Add-Ins を開き、`+` から `scripts/yubi_dm_build` フォルダを登録する。
3. `yubi_dm_build` を実行する。`src/` を読み、`out/` を上書きする。ドキュメントは未保存で開くので File > Save で保存する。

寸法を変えるときは `tools/offline/recipe.py` を編集して `src/recipe.json` を作り直す ([tools/offline/README.md](tools/offline/README.md))。

## ライセンスと出典

- この設計は Toyota Motor Corporation の YUBI (CERN-OHL-W v2) の改変物で、同じ **CERN-OHL-W v2** で公開する。
- `src/OpenArm2_wrist_context.step` とアセンブリ内の OpenArm 手首・DM4310 の形状は Enactic の OpenArm 2.0 CAD (CERN-OHL-S v2) からの抜粋で、参照用。

詳細は [NOTICE.md](NOTICE.md)。

## Sources

- [Toyota/yubi-hw](https://github.com/Toyota/yubi-hw) (commit dd8bd13)
- [enactic/openarm_hardware](https://github.com/enactic/openarm_hardware)、[OpenArm](https://openarm.dev/)
- DM-J4310-2EC V1.1: [スイッチサイエンス](https://www.switch-science.com/products/10836)、外形図は [enactic/damiao](https://github.com/enactic/damiao)
