# Chibi-T_KnockShield

ノックセンサ（Bosch KS4-P）と TPIC8101 で、**燃焼 1 回ごとのノック強度と実点火角**を記録する計測装置。
Arduino UNO R4 Minima 用のシールドとスケッチで、進角調整（[UNOR4_Chibi-T_EFI #31](https://github.com/todateman/UNOR4_Chibi-T_EFI/issues/31)、[#33](https://github.com/todateman/UNOR4_Chibi-T_EFI/issues/33)）に使う。

- **ECU とは別の UNO R4 に載せる。** ECU の信号は読むだけで、点火・噴射の制御はしない
- 調整時だけ使い、大会では外す
- ノックの周波数と窓の角度は、先にオシロ（DHO804）で確かめる。この装置の出力は 1 窓につき 1 つの値だけで、ノックと打音・着座音は見分けられない

## 状態

| 項目 | 状態 |
| --- | --- |
| スケッチ | 初版。PC 上の模擬試験と R4 Minima 用のビルドまで。**実機では未確認** |
| 集計スクリプト | 初版。模擬データで確認済み |
| 回路 | 設計メモ（[docs/circuit.md](docs/circuit.md)）、部品表（[docs/bom.md](docs/bom.md)）、KiCad の回路図と基板 v0.3（[hardware/](hardware/)、ERC・DRC 済み）。**発注済み。実機では未確認** |

## 測り方

1. IGN_OUT の立ち上がり（火花）に近い NE_Z を圧縮上死点とする
2. 上死点後 10〜50° を**ノック窓**、80〜120° を**基準窓**として、TPIC8101 で積分する
3. `ki` =（ノック窓の値 ÷ 窓の時間）÷（基準窓の値 ÷ 窓の時間）。どちらも無信号時の値を引いてから計算する

一度同期すれば、点火が止まっても惰性で回っている間は測り続ける（背景ノイズの確認に使える）。
圧縮上死点は ECU の火花から判断するので、**ECU の頭出しが 360° ずれていると、この装置も同じだけずれる**。

## 使い方

```sh
pio run -t upload            # ECU ではなく、計測用の UNO R4 に書き込む
pio device monitor | tee run1.csv
```

測定時は **VIN（6〜24 V）から給電する**。USB だけでは 5V が約 4.7 V に下がり、TPIC8101 の推奨範囲を割る。

### コマンド（115200 bps、改行つき）

| コマンド | 内容 |
| --- | --- |
| `?` | 現在の設定を表示 |
| `FREQ 0x39` | 中心周波数。`0x38` 13.72 / `0x39` 14.36 / `0x3A` 15.07 / `0x3B` 15.84 kHz |
| `GAIN 0x22` | ゲイン（0 = 2.0 〜 63 = 0.111）。ノックなしの運転で、出力が 3000〜5000 になる値にする |
| `TAU 10` | 積分時定数（0 = 40 µs 〜 31 = 600 µs、10 = 100 µs） |
| `KWIN 10 50` / `RWIN 80 120` | ノック窓・基準窓 [°ATDC] |
| `THR 3000 1.8` | 3000 rpm 未満のしきい値。rpm の昇順で最大 8 行。最後の行より上は最後の値を使う |
| `THR CLEAR` | しきい値を消す |
| `ZERO` | 無信号時の値を測り直す（エンジン停止中だけ） |
| `RUN 0` / `RUN 1` | CSV の出力を止める / 再開する |

設定は電源を切ると初期値に戻る。結果は `# OK` / `# ERR` で返る。

### CSV

`seq,ms,rpm,spark_btdc_deg,dwell_us,knock_adc,ref_adc,win_us,ref_us,ki,flags`

`#` で始まる行は設定値とメッセージ。`flags` は 16 進で、複数の値を足し合わせたもの。

| 値 | 意味 | 集計 |
| --- | --- | --- |
| `1` | 火花が見つからない | 除外 |
| `2` | 1 ms 未満の点火パルスを無視した | 使う |
| `4` | 途中で同期が外れた | 除外 |
| `8` | 圧縮と排気の判定を入れ替えた | 使う |
| `10` | ADC の読み取りが間に合わなかった | 除外 |
| `20` | 設定変更中 | 除外 |
| `40` | 出力がほぼ飽和（ゲインか時定数を見直す） | 使う（`ki` は実際より小さい） |
| `80` | 基準窓の値が小さすぎる | 除外 |
| `100` | 窓の時間が 0.5〜10 ms の外（クランキング中など） | 除外 |
| `200` | しきい値を超えた | 使う |
| `400` | 窓を開く角度を過ぎてから同期した | 除外 |

### 集計

```sh
python3 tools/knock_report.py sweep.csv --base retard.csv   # 遅角側の運転からしきい値を決める
python3 tools/knock_report.py sweep.csv --thr 1.8 --out summary.csv
```

## 試験（実機なし）

```sh
g++ -std=c++17 -o test/host/run test/host/test_cycle_tracker.cpp && test/host/run
g++ -std=c++17 -Itest/host/mock -o test/host/run_main test/host/test_main.cpp && test/host/run_main
python3 tools/test_knock_report.py
```

## 構成

| ファイル | 内容 |
| --- | --- |
| `src/cycle_tracker.h` | 圧縮上死点・実点火角・窓の角度の判定（Arduino に依存しない） |
| `src/main.cpp` | 割り込み、TPIC8101、ADC、CSV、コマンド |
| `src/tpic8101.h` | TPIC8101 のコマンドと換算表 |
| `tools/knock_report.py` | 回転域 × 実点火角ごとの集計 |
| `docs/circuit.md` | 回路の設計メモと試作の確認手順 |
| `docs/bom.md` | 部品表 |
| `hardware/` | KiCad 10 の回路図、基板、自作のシンボルとフットプリント。`production/` は発注に使った製造データ |

## 参考

- [TPIC8101 データシート](https://ti.com/lit/gpn/TPIC8101)
- [Bylund Automotive Knock Shield 2](https://www.bylund-automotive.com/research/knock2/index.html): 機能とピン割り当ての参考。回路図とサンプルコード（GPLv3）は流用していない

## ライセンス

MIT
