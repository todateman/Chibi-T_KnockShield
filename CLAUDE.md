# CLAUDE.md

ノック検出シールド（TPIC8101 + Arduino UNO R4 Minima）。要件と進み具合は
[UNOR4_Chibi-T_EFI #33](https://github.com/todateman/UNOR4_Chibi-T_EFI/issues/33)、
使い道（進角調整）は [#31](https://github.com/todateman/UNOR4_Chibi-T_EFI/issues/31)。

## 決まりごと

- 返答、資料、変更の説明は日本語で書く
- **実機で確かめていないことを「確認済み」と書かない**。PC 上の模擬試験・ビルドの確認と、実機での確認を書き分ける
- push とイシューへの投稿は、ユーザーに確認してから行う
- Knock Shield 2（Bylund Automotive）の回路図とサンプルコード（GPLv3）は流用しない。回路は TI のデータシート SLIS110C（https://ti.com/lit/gpn/TPIC8101）から起こす。Knock Shield 2 は機能とピン割り当ての参考にとどめる

## 前提

- エンジン: 50cc 単気筒 4 スト、ピストン径 φ38、スロットルなしの常時全開
- 燃料: Renewablaze Nihon R100
- ノック周波数: 計算値で約 14.7 kHz（13.9〜15.4 kHz）。**実測はまだ**
- センサ: Bosch KS4-P（0 261 231 188、2 ピン Jetronic）
- ECU（UNOR4_Chibi-T_EFI）とは**別の UNO R4** に載せる。ECU の信号（NE_A / NE_Z / IGN_OUT）は読むだけで、制御はしない
- ECU 側の PR #32（点火を角度条件だけで決める修正）は未マージで、実機確認もまだ

## 現在の状態

- スケッチは初版。PC 上の模擬試験と、PlatformIO（Arduino コア 1.4.1）でのビルドまで
- センサ入力の結線はデータシートの図と一致している
- 回路図と基板 v0.3 は `hardware/`（KiCad 10）。ERC の違反は 0。DRC は M1 の値の表記違いの警告 1 件だけ。基板 5 枚（うち 2 枚に部品実装、J1・J2 は除外）を JLCPCB に発注済みで、まだ届いていない
- UNO のフットプリントは自作の `UNO_R4_Shield` を使う（KiCad 標準のものは、表面に置くと鏡像になる）
- 未確認: 実機のすべて

## コードを読んでも分かりにくい点

- D2/D3 の割り込み優先度を 4 に上げている（`raiseIrqPriority()`）のは、6000 rpm で約 28 µs ごとに来る NE_A を、USB 処理で取りこぼさないため
- SPI のエコーが同じフレームで返るか次のフレームで返るかを確認できていないので、`applyConfig()` は両方を許している。データシート（8.4.3、Figure 1）では同じフレーム。実機で確かめたら片方に絞る
- 圧縮上死点は、火花に近いほうの NE_Z とする。進角 0° のクランキングでは、火花が上死点の直後に来るため
- `src/cycle_tracker.h` は Arduino に依存させない。PC 上の試験（`test/host`）でそのまま使うため
- VREF のコンデンサは 22 nF（データシート本文の標準値。Figure 5 は 100 nF）。Knock Shield 2 の部品表にある 4.7 µF の接続先は確認できていない

## 試験とビルド

```sh
g++ -std=c++17 -o test/host/run test/host/test_cycle_tracker.cpp && test/host/run
g++ -std=c++17 -Itest/host/mock -o test/host/run_main test/host/test_main.cpp && test/host/run_main
python3 tools/test_knock_report.py
pio run
```

## 進める順番

1. 上の試験 3 つと `pio run` を実行し、結果を報告する
2. データシートの PDF を取得し、図を画像として見て、`docs/circuit.md` の【要確認】を確定する（特にセンサ入力、水晶まわり、未使用の CH2）
3. 確定した内容で `docs/circuit.md` を直し、試作用の部品表を作る
4. KiCad で回路図を作り、ERC を通す。基板の設計は、ブレッドボードで試作した後にする
   - 2026-12-24 変更: JLCPCB の費用しだいで試作を省くため、基板を先に設計した（v0.3 で、シミュレーションの結果から C5・C6 を 15 pF にし、C10 を追加）。2026-12-25 時点で発注済み
