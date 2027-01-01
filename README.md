# Tab5 VOCODER

M5Stack Tab5 + Unit Mini PDM (U089) リアルタイム・ボコーダー。

## 必要なもの
- M5Stack Tab5
- Unit Mini PDM (U089) + 短いGroveケーブル (20cm程度。1mケーブルはノイズが増えます)
- USB MIDIキーボード (任意。なくてもPITCHボタンで音程変更可)
- 外部スピーカーまたはヘッドホン (推奨)

## 使い方
1. U089をTab5のPort Aへ接続
2. Arduino IDEで書き込み (EspUsbHostライブラリが必要)
3. U089に向かって話す。鍵盤でキャリア音程を変更

## 機能
- プリセット: SINGLE / MACHINE VOICE (マイナーコード) / NORMAL (メジャーコード)
- OCT DOWN / OCT UP トグル
- CHORUS / REVERB (強さ1〜3)
- VOL / PITCH ボタン
- ヘッドホン接続時は内蔵スピーカーを自動ミュート

作者: かずとも/KAZUTOMO with Muse
