MZ-1500 Emulator for Raspberry Pi Pico
---
![screenshot](/pictures/screenshot00.jpg)
SHARP MZ-700/1500 のエミュレータです。
以下の機能を実装しています。

- メイン RAM(64KB)
- VRAM
- PCG (MZ-1500)
- テープ
- QD(読み込みのみ)
- FD(読み込みのみ)
- Beep
- PSG
- RAM ファイル (MZ-1R18)

速度は調整していませんが、単純にCPU の速度は実機より数割増し、描画は少し遅めなのでほぼトントンと思われます。

---
# 配線など

BML3 や FM-7 エミュレータと同じです

- GPIO0 VGA:H-SYNC
- GPIO1 VGA:V-SYNC
- GPIO2 VGA:Blue
- GPIO3 VGA:Red
- GPIO4 VGA:Green
- GPIO6 Audio

VGA RGB 信号との間には 220~270 ohm 程度の抵抗を直列に入れてください。
VGA、Audio の　GND に Pico の　GND を接続してください。

---
# キーボード

Pico の USB 端子に、OTG ケーブルなどを介して USB キーボードを接続します。
USB キーボードに存在しないキーは以下のように割り当てています。

- 英数 → Tab
- カナ → カタカナ・ひらがな
- GRAPH → ALT

また F12 でメニュー画面に移ります。
QD イメージや MZT イメージの操作ができます。

---
# VGA

~~いつもの VGA 出力ですが、データ量節約のため 320x400 ドットで描画しています。~~
~~PCG の変更があるたびに、キャラクタ単位で書き換えているので、グラフィック命令の速度が遅いです。~~

(追記:2026-12-27)
偽1500のコードを使って全面的に書き換えました。

---
# テープ

いつもと違って、UART 入出力に対応していません。
LittleFS 上の MZT 形式のファイルをロード・セーブに用います。

---
# QD

QDF / MZT 形式のファイルの読み込みのみ対応しています。
littleFS 上においてください。

LittleFS の扱い方については、
[こちらの記事を参照](https://shippoiincho.github.io/posts/39/)してください。

---
# FD

D88 形式のディスクイメージの読み込みにのみ対応しています。
TF-DOS の動作を確認していますが、DiskBASIC などの起動は未確認です。

---
# ROM など

いつものように純正ROM が必要です。
いくつかの互換ROM が存在していますので、そちらを利用することも可能です。

- MZ-700 として使用するなら、以下の互換ROMが使用できます。

MZ-NEWMON
http://mzakd.cool.coocan.jp/mz-memories/mz700win.html##6

漢字 ROM は互換 FONT で動作確認していますが、辞書 ROM の動作は未テストです。

コンパイル済みバイナリは `prebuild` ディレクトリ以下にあります。
中身はどちらも MZ-1500 ですが、1500向けビルドは辞書ROMが有効になっています。

- mz1500emulator.uf2   拡張ROM使用
- mz700emulator.uf2    拡張ROM非使用 (MZ NEWMON 向け)

各 uf2 を、Pico に書き込むのと合わせて、ROM ファイルを Pico に置きます。

picotool を使う場合は、以下の通りで行けると思います。
(picotool は pico-sdk に含まれています)

```
$ picotool load -v -x IPL.ROM -t bin -o 0x10030000
$ picotool load -v -x FONT.ROM -t bin -o 0x10034000
$ picotool load -v -x EXT.ROM  -t bin -o 0x10038000   (必要に応じて)
$ picotool load -v -x KANJI.ROM -t bin -o 0x10040000   (必要に応じて)
$ picotool load -v -x DICT.ROM -t bin -o 0x10060000   (必要に応じて)
```

MZ-700 として使う場合は、EXT.ROM の書き込みは不要ですが、過去に書き込んだものがあると起動してしまうので、
気になる場合は、あらかじめフラッシュの消去を行ってください。

1500 用ビルドでは辞書ROM を置く場所を開けるために、Littlefs のファイルシステムサイズが　128KiB すくない、1408KiB になります。

```
$ mklittlefs -b 4096 -s 1441792 -c ./mzsoft mzsoft.img
```

---
# 制限事項

- 最初に起動する際に LittleFS のフォーマットで固まることがあります。(リセットでOK)
- ~~辞書ROMの動作確認をしていません。~~
- ~~Pico SDK 2.0 ではうまく動かないかもしれません。~~

---
# ライセンスなど

このエミュレータは以下のライブラリを使用しています。

- [Z80](https://github.com/redcode/Z80/tree/master)
- [Zeta](https://github.com/redcode/Zeta)
- [VGA ライブラリ(一部改変)](https://github.com/vha3/Hunter-Adams-RP2040-Demos/tree/master/VGA_Graphics)
- [LittleFS](https://github.com/littlefs-project/littlefs)

---
# Gallary

![S-BASIC](/pictures/screenshot01.jpg)
![GAME1](/pictures/screenshot02.jpg)
![GAME2](/pictures/screenshot03.jpg)