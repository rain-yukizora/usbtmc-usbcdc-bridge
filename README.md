# USBTMC USBCDC Bridge（RP2350-USB-A 版）

USBTMC↔UART 変換器（Pico 2 版）の派生形です。物理 UART の代わりに **USB ホスト**で USB シリアルデバイスを駆動します。主な狙いは、SS7012（日置）の内蔵 PL2303TA を Windows 11 のドライバ問題に触れずに使うことです。PC からはシリアルデバイスは見えず、本機が USBTMC 計測器（および CDC シリアル）として見えます。対応する USB シリアルは PL2303 のほか、TinyUSB CDC ホストのドライバが扱える FTDI／CP210x／CH34x と、標準 CDC-ACM の機器です（FTDI と標準 CDC は実機確認済み、CP210x／CH34x は未確認です）。

## 構成

```
PC ──USB-C── RP2350-USB-A ──USB-A── SS7012（PL2303TA）
              ネイティブUSB          PIO-USB ホスト
              = デバイス             (GP12=D+ / GP13=D-)
              USBTMC + CDC 複合      TinyUSB CDCホストの
                                     PL2303ドライバで駆動
```

- デバイス側（USB-C）：USBTMC/USB488 ＋ CDC の複合デバイス。変換動作・CONV ローカルコマンド・CDC の随時送信／受信の仕様は UART 版と同一です（コマンド一覧は後述の「ローカルコマンド」を参照）。終端は送られてきたものをそのまま中継し（`\r\n` は `\r\n` のまま）、終端なしで届いたメッセージには `\n` を付けます。SS7012 へは `\r\n` 終端で送れば、そのまま CRLF で届きます。USBTMC のクエリへの応答も、クエリと同じ終端で返します（CDC への応答は、届いたバイトから随時、機器からの終端を含めてそのまま返します）。なお、USBTMC から送ったコマンドへの応答は `?` の有無にかかわらず集められ、応答の中の `\n` では確定せず、最後のバイトから 500 ms の無受信で確定します（複数行の応答も1つの応答として返ります。独自コマンドの複数メッセージ応答への対応です）。何も来なければ、`?` なしは 500 ms で送信のみとして完了し、`?` 付きは最大 5 秒待ちます。
- ホスト側（USB-A）：コア1 で TinyUSB ホストスタック＋Pico-PIO-USB を動かし、PL2303（VID 067B / PID 2303）を認識します。DTR/RTS は列挙時に自動で ON になります。抜き差し（ホットプラグ）対応です。ログ ON 時は接続／切断が CDC ログに表示されます。
- **ホスト状態 LED**：基板の RGB LED（WS2812、GPIO16）がホスト側の状態を示します。未接続＝オレンジ、認識完了＝緑、接続されているのに認識できない＝赤です。ホスト側の通信中は緑が 100 ms 周期（50 ms 点灯／50 ms 消灯）で点滅します（最後のバイトから 250 ms は点滅継続）。挿した直後の列挙中（認識中、最大 2 秒）はオレンジが 100 ms 周期で点滅し、列挙のたびに赤がちらつかないようにしています。緑・赤のどちらの状態からでも、機器を抜くとオレンジ（点灯）に戻ります。WS2812 は PIO で駆動し、pioasm 生成ヘッダ（`ws2812_pio.h`）をスケッチフォルダに同梱しているため、追加ライブラリは不要です。明るさは眩しくないよう抑えてあります。
- シリアル設定（CONV 設定／CDC ラインコーディング追従）は PL2303 のラインコーディングとして適用されます。未接続の間に変更された設定は、接続された時点で反映されます。

VISA アドレスは `USB0::0xCAFE::0x4023::<シリアル>::2::INSTR` 形式です（USBTMC はインターフェース 2、CDC は 0/1。PID は UART 版の 4022 と区別して 4023）。デバイスクラスは 0 にしています（EF/02/01 だと NI-VISA が USBTMC を列挙しません。逆に USBTMC をインターフェース 0 に置くと Keysight が接続できないため、クラス 0＋この並びが両対応の組み合わせです。2026-12-03 実機確認）。

## ハードウェア準備（必須）

- **R13 の取り外し**：RP2350-USB-A の USB-A ポート D+ にはデバイス用プルアップ抵抗 R13（1.5 kΩ）が実装されており、付けたままだとホストとしてホットプラグ検出ができません（フルスピード機器を起動前に接続したときだけ認識します）。ホットプラグ対応のため、R13 を取り外してください。場所は基板ピン 6 の近くの抵抗です。取り外すと USB-A ポートはデバイスとしては使えなくなりますが、本機ではホスト専用なので問題ありません。
- 接続：PC と基板は USB-C、SS7012 と基板は USB-A ⇔ SS7012 の USB 端子を通常の USB ケーブルで接続します。RS-232 レベル変換や配線は不要です。

## Arduino IDE の設定

| 項目 | 設定 |
|---|---|
| ボード | Generic RP2350（専用定義がないため） |
| Flash Size | 2MB (no FS) |
| CPU Speed | 120 MHz（固定。PIO-USB の都合で 12 MHz の倍数が必須なことと、定格 150 MHz へのオーバークロックを避けるため、120 MHz 以外を選ぶとスケッチ冒頭の `#error` でコンパイルが止まります） |
| USB Stack | Adafruit TinyUSB |

### ライブラリ

- **Pico PIO USB**（sekigon-gonnoc）をライブラリマネージャからインストールしてください。

### platform.local.txt（PL2303 ドライバの有効化）

TinyUSB の CDC ホストには PL2303 ドライバが含まれていますが、既定では無効です。同梱の `platform.local.txt` を、arduino-pico コアの `platform.txt` と同じフォルダにコピーして IDE を再起動してください。

- 配置先の例：`...\Arduino15\packages\rp2040\hardware\rp2040\<バージョン>\platform.local.txt`
- 内容は `-DCFG_TUH_CDC_PL2303=1` を C／C++ 両方のコンパイルに渡す2行です。このコアでビルドする全スケッチに効きますが、害はありません（ホスト用シリアルドライバが1つ増えるだけです）。

注意：お使いのコア（5.4.2）に同梱の Adafruit TinyUSB Library（3.7.2）に PL2303 ホストドライバが含まれていない場合、この定義だけでは PL2303 は認識されません。ライブラリフォルダ内の `src\class\cdc\cdc_host.c` に `pl2303` の文字列があるかで確認できます。無い場合は arduino-pico コアの更新が必要です（6.3.2／TinyUSB 3.7.7 で収録を確認済みです）。

### CFG_TUD_USBTMC のパッチ（デバイス側・必須）

USBTMC を有効にするためのコア側パッチです。コア同梱の `tusb_config_rp2040.h`（`...\packages\rp2040\hardware\rp2040\<版>\libraries\Adafruit_TinyUSB_Arduino\src\arduino\ports\rp2040\`）の `CFG_TUD_VENDOR` ブロックの後ろに次を追加してください。パッチ済みのファイル（コア 6.4.0 版）は同梱の `patch/` フォルダーにも入っていますので、そちらを上書きコピーしても同じです。

```c
#ifndef CFG_TUD_USBTMC
#define CFG_TUD_USBTMC 1
#endif
#ifndef CFG_TUD_USBTMC_ENABLE_488
#define CFG_TUD_USBTMC_ENABLE_488 1
#endif
#ifndef CFG_TUD_USBTMC_ENABLE_INT_EP
#define CFG_TUD_USBTMC_ENABLE_INT_EP 1
#endif
```

コア 6.3.2 では既定で定義済みでしたが、6.4.0 では入っていません。コアをアップデートするとパッチは消えますので、その際は再度適用してください。

なお、`CFG_TUD_USBTMC_ENABLE_488` の行が効いていない環境では、ケーパビリティ取得コールバックの宣言型が変わるため、旧版の基盤ファイルではコンパイルエラー（conflicting declaration of `tud_usbtmc_get_capabilities_cb`）になりました。同梱の基盤ファイルは両方の宣言型に対応済みですので、その環境でもコンパイルは通ります。ただし 488 が無効な状態では USB488 の機能（`*TRG`、ステータスバイト読み取り）が使えません。フル機能には上記パッチの3行が全て効いていることが必要です。

## ローカルコマンド（CONVerter サブシステム）

先頭が `CONVerter` / `CONV` のメッセージはホスト側デバイスへ送られず、変換器が処理します。長短どちらの形でも書けます（例: `CONVERTER:SERIAL:BAUDRATE?` ＝ `CONV:SER:BAUD?`）。大文字小文字は区別しません。

| コマンド | 動作 |
|---|---|
| `CONV:SER:BAUD 9600` / `CONV:SER:BAUD?` | ボーレート設定／照会（300〜921600） |
| `CONV:SER:PAR NONE\|EVEN\|ODD` / `CONV:SER:PAR?` | パリティ設定／照会 |
| `CONV:SER:STOP 1\|2` / `CONV:SER:STOP?` | ストップビット設定／照会 |
| `CONV:SER?` | 全設定を一括応答（例: `9600,NONE,1`） |
| `CONV:CDC:LOG ON\|OFF` / `CONV:CDC:LOG?`（`CONV:CDC?` でも可） | CDC デバッグログの ON／OFF と照会（ホスト側の接続イベントや機器情報の表示もこのログに出ます） |
| `CONV:CDC:SER:MODE LINE\|CONV` / `CONV:CDC:SER:MODE?` | CDC からの送信に使うシリアル設定の選択（LINE＝仮想シリアルの設定、既定／CONV＝`CONV:SER` の設定）と照会 |
| `CONV:CDC:SER?` | CDC からの送信で実際に効いている設定の一括応答（例: `115200,NONE,1`。データビットが 8 以外のときだけ4項目目に付きます） |
| `CONV:IDN?`（または `CONV?`） | 変換器の識別応答 `AmagasaLaboratory,USBTMC-USBCDC-Bridge,000001,1.0.1` |
| `CONV:ERR?` | 変換器のエラーキュー（読むとクリア。不正な値は `-224`、不明なヘッダは `-113`） |

- ここでのシリアル設定は、ホスト側 USB シリアルデバイスのラインコーディングとして適用されます。未接続の間に変更された設定は、接続された時点で反映されます
- CONV 設定側のデータビットは 8 固定、フロー制御はなしです（CDC のラインコーディング追従時はデータビット 5〜8 にも従います）
- 設定は即時反映され、フラッシュに自動保存されます（電源を入れ直しても残ります）。工場出荷時の初期値は **9600／NONE／1**、ログは **OFF**、CDC モードは **LINE** です
- ローカルコマンドは USBTMC／CDC のどちらからでも使えます

## 動作確認の状況

- arduino-pico コア **6.3.2** / Adafruit TinyUSB 3.7.7 でコンパイル成功（Generic RP2350・2MB、120 MHz、Flash 97,024 B / RAM 36,752 B）。488 無効を再現したビルドでも成功（Flash 96,456 B）。240 MHz では `#error` で止まることも確認済みです。
- 生成 ELF に PL2303 ドライバ（`pl2303_open` / `pl2303_set_line_coding`）がリンクされていることを確認済みです。FTDI／CP210x／CH34x のドライバ（`ftdi_open` / `cp210x_open` / `ch34x_open`）もコアの標準設定で有効になっており、同じ ELF に入っています。
- 実機確認済みです（2026-12-02〜03、RP2350-USB-A 実機）：
  - FT232R（FTDI）：認識し、ループバックで両チャネルの応答を確認
  - DT4900-01（PL2303）＋ DT4255：`*IDN?` が USBTMC／CDC の両チャネルで応答。Keysight Connection Expert の自動検出と、USBTMC 経由の測定クエリ（`:FETCCNT?`）も確認
  - SS7012（内蔵 PL2303TA）：CDC チャネルで通信を確認。Windows 11 のドライバ問題を回避できることを実証
  - CA500（標準 CDC）：CDC チャネルで `*IDN?` の応答を確認。USB-A の VBUS 給電のみで動作
  - NI-VISA 環境（NI MAX／VISA テストパネル）でも DT4255 への USBTMC 通信を確認（デバイスクラス 0 の構成）
- 残りの確認項目は、SS7012／CA500 の USBTMC チャネル経由の通信と、ホットプラグの繰り返し確認です。同梱 UF2 は 120 MHz 版（`USBTMC_USBCDC_Bridge_rp2350-usb-a.uf2`）のみです。
- 確認手順の目安：書き込み後、CDC ポートをターミナルで開き `CONV:CDC:LOG ON` にしてから SS7012 を抜き差しすると、接続イベントと機器情報が表示されます。その状態で `*IDN?` を送ると SS7012 の応答が返ります。USBTMC 側は `bridge_test.py`（PyVISA）でも確認できます。
- **接続機器のログ（LOG ON 時）**：USB-A 側に機器を挿すと `USB serial: device connected`、列挙が完了すると機器情報ブロック（VID:PID、メーカー／製品／シリアル文字列、USB バージョンとデバイスリリース、デバイスクラス、各インターフェースのクラスとエンドポイント数、VID/PID からのチップ推定、認識できたかどうか）が表示され、抜くと `USB serial: device disconnected (was VID:PID ...)` と表示されます。認識できなかった機器の素性を調べる材料として使えます。列挙自体が完了しない機器については、その旨（`did not enumerate`）が表示されます。

## 制限（UART 版と共通）

- 対象は ASCII のテキスト通信のみ（バイナリ不可）。フロー制御なし。
- ローカルコマンド（`CONV:…`）と完全一致する行は変換器が処理します。
- ホスト側で認識できるのは、TinyUSB CDC ホストのドライバが扱える USB シリアル（PL2303／FTDI／CP210x／CH34x）と標準 CDC-ACM の機器です。それ以外の USB 機器は認識しません。
- VID 0xCAFE は TinyUSB のデモ用 ID です。個人のベンチ用途の範囲でお使いください。
