[English](README.md) | **日本語**

# Meridian_LITE v1.4.0

Meridian_LITEは, ロボットのリアルタイムなデジタルツイン化を実現する[Meridian flow system](https://meridian-oss.github.io/)の一部です.  
ESP32等のwifi付きマイコンボードに当リポジトリのファイルを書き込み, ロボットに搭載して使用します.  
センサーやサーボを制御しながら, PC等のデバイスとロボットの状態情報を100Hzの頻度で共有することができるようになります.  

<img width="100%" alt="Meridian flow system lite" src="https://raw.githubusercontent.com/Ninagawa123/Meridian_LITE/main/docs/images/Meridian_flowsystem_lite.png">

## Meridian flow systemとは

システムの中核は[**Meridim90**](https://ninagawa123.github.io/Meridian_info/#Protocol/Meridim90/overview90/) というコンパクトで汎用的なデータ配列です.  
このデータ配列が中間プロトコルとしてデバイス間を高速に循環することで, リアルタイムな状態データの共有を実現します.  
Meridim90の介在により, メーカーの異なる複数のコマンドサーボやセンサ, Mujoco, ROSなど既存のさまざまな開発環境やシミュレータと共存, 連携できるようになるのが大きな強みです.  
Meridim配列を扱うシステム全体を総称してMeridian flow system, 以降Meridianと略します.  

[![sync](https://img.youtube.com/vi/4ymSV_Dot-U/0.jpg)](https://www.youtube.com/watch?v=4ymSV_Dot-U)

Meridian_LITE は、その ESP32（ESP32-DevKitC）版です.  
Meridianはオープンソースプロジェクトとして2021年に開始し, 現在も様々なハードウェア, ソフトウェアへの対応を進めています.  

<br><hr>  

# Getting Started

マイコンボードへの書き込みから起動, PCとのリアルタイム通信までを説明します.  
Windows / Mac / Ubuntu で手順はほぼ同じです.  
  
## 0. 用意するもの
- [ESP32-DevKitC](https://www.espressif.com/en/products/devkits/esp32-devkitc/overview)（ESP32-WROOM-32 / ESP32-WROVER-E）
- データ通信のできる USB ケーブル（充電専用のケーブルでは書き込めません）  
- WiFi につながる PC（Windows 10 / 11, macOS, Ubuntu 22.04 / 24.04）  
- **2.4GHz** の WiFi アクセスポイント（ESP32 は 5GHz にはつながりません）  
- [Google Chrome](https://www.google.com/chrome/)（Windows は Edge でも可）. ESP32 への書き込みに使います.  
- [Visual Studio Code](https://code.visualstudio.com/)（VS Code）. Windows はセットアップ用スクリプトでも入れられます.  
  
## 1. ファイルをダウンロードする  

このページ右上の「Code」→「Download ZIP」でダウンロードし, わかりやすい場所に展開します（`git clone` でもかまいません）.  
展開したフォルダ（以下「Meridian_LITE フォルダ」）には, 次のファイルが入っています.  
  
```
Meridian_LITE フォルダ
├── setup_windows.bat          // Windows 用セットアップ
├── setup_mac.command          // Mac 用セットアップ
├── setup_ubuntu.sh            // Ubuntu 用セットアップ
├── meridian_config_editor.html // 設定画面（Config Editor）
├── Meridian_console_lite.html  // ブラウザ版コンソール
└── Meridian_LITE_for_ESP32     // ESP32 のプログラム（config.h, keys.h など）
```
  
## 2. セットアップ用スクリプトを実行する
PlatformIO（ESP32 のビルドと書き込みに使うツール）と, ESP32 用のツール・ライブラリをまとめて入れます.  
  
| OS | 起動のしかた |
|---|---|
| Windows | `setup_windows.bat` をダブルクリック |
| Mac | ターミナルを開き, `bash ` （最後に空白）と入力してから `setup_mac.command` をターミナルにドラッグ＆ドロップし, Enter |
| Ubuntu | 端末を開き, `bash ` （最後に空白）と入力してから `setup_ubuntu.sh` を端末にドラッグ＆ドロップし, Enter（「zenity がありません」と出たら `sudo apt install zenity` を実行してからやり直す） |

> **Mac / Ubuntu:** スクリプトはダブルクリックせず, 上の表のとおりターミナルから起動してください. ダブルクリックすると「ファイル“setup_mac.command”は, 適切なアクセス権限がないために実行できません.」や「開発元を確認できないため開けません」と出ることがあります. そのときは「OK」を押して, ターミナルから起動し直します（`bash` で起動すれば実行権限がなくても動きます）.  
  
1. 作業の一覧（チェックリスト）が出ます. **最初からチェックが入っている作業はそのまま**にして実行します.  ［済］は終わっている作業です.
2. 一番下の「**最後に VS Code でプロジェクトを開く**」にもチェックを入れます.  
3. 途中で確認のダイアログが出たら「実行する」を押します. 管理者の作業（ファイアウォールなど）では, パスワードや Windows の確認画面（UAC）が出ます.  
4. 「ESP32 のツールとライブラリ」のダウンロードには数分〜十数分かかります. 進捗バーが動いている間は待ちます.  
5. 最後に結果の一覧が出ます. すべて「✔」なら完了です. 「✗」があるときは, 同じフォルダのログ（`setup_windows.log` / `setup_mac.log` / `setup_ubuntu.log`）を確認し, スクリプトをもう一度実行します（何度実行しても安全です）.  
  
- **Ubuntu**: 「dialout グループ」を入れたときは, 一度ログアウトしてログインし直してください（USB で書き込めるようになります）.  
- **Mac**: ダブルクリックで開くと macOS に止められることがあるので, 上のようにターミナルから実行してください.  
  
## 3. VS Code の制限モードを解除する（大事）  
スクリプトの最後で VS Code が `Meridian_LITE_for_ESP32` フォルダを開きます.  
VS Code は, 初めて開いたフォルダを「**制限モード**」（Restricted Mode）で開きます. **制限モードのままでは PlatformIO が動かず**, このあとの「Open Config Editor」が出てきません. 次のどちらかで解除します.  
  
**A. 確認の画面が出たとき（初めて開いたとき）**  
「このフォルダー内のファイルの作成者を信頼しますか?」（Do you trust the authors of the files in this folder?）と出たら,  
→「**はい、作成者を信頼します**」（Yes, I trust the authors）を押します.  
（「いいえ、制限モードで続行します」を押してしまったときは B へ）  
  
**B. すでに制限モードで開いているとき**  
次のどれかが見えていれば制限モードです.  
- 画面の上に「制限モードは安全にコードを閲覧するためのものです…」（Restricted Mode is intended for safe code browsing…）という帯が出ている.  
- 画面左下（ステータスバーの左端）に「**制限モード**」（Restricted Mode）と出ている.  
  
解除のしかた :  
1. 帯の「**管理**」（Manage）, または左下の「**制限モード**」を押します.  
2. 「ワークスペースの信頼」（Workspace Trust）のタブが開きます.  
3. 「**信頼する**」（Trust）のボタンを押します.  
   （帯もボタンも見つからないとき: `Ctrl+Shift+P`（Mac は `Cmd+Shift+P`）→「ワークスペースの信頼を管理」（Workspaces: Manage Workspace Trust）と入力して選ぶと, 同じタブが開きます）  
  
解除できると, 帯と左下の「制限モード」の表示が消えます.  


## htmlファイルによるConfig.hの設定  
  
「meridian_config_editor.html」をChromeブラウザで開くことでも, 各種設定が可能です.  
  
<img width="600" alt="GettingStarted_Download" src="./docs/images/GettingStarted_html1.png">  
1. 画面上部の「Load Config」ボタンを押し, ファイルの選択からMeridian_LITE(等) > Meridian_LITE_for_ESP32 > config.h を開く.<br>  
2. 画面上部の「Preset:」で「ESP32_TEST」等を選択.　サーボは動作せず,ダミー信号を送信するテストモードです.  <br>  
3. 「keys.h Settings」に現在のPCのIPアドレスを入力. (MyIPボタンで, ターミナルでのIPの調べ方が示されます.)<br>  
4. その他,必要な項目があれば設定をします.<br>  
5. 画面上部の「Save Config」ボタンを押すことでconfig.hが上書きされます.<br>  
6. VS CODEに戻り, ESP32-DevKitCへアップロードします.<br>  

## Meridian consoleの導入と起動
### Meridian consoleの導入  
PC側のMeridain通信ソフトの一つである[Meridian console](https://github.com/Ninagawa123/Meridian_console)を起動します.    
ダウンロードや導入の方法については下記のURLに従ってください.  
https://github.com/Ninagawa123/Meridian_console  

さきほど書き留めた**ESP32's IP address**が必要となります.  

### Meridian consoleの起動  
Meridian consoleを起動し, ESP32DevKitCの電源が入っていると自動的に通信が始まります.  
通信が成功すると, Meridian consoleが動きはじめます.  
画面下部の **PCframe**と**BOARDframe**がカウントアップされ, **99~100Hz**の表記があれば通信成功です.
Preset:ESP32_TESTが選択されていれば, Left系ID0番のサーボに, サインカーブの値がダミー値として送信されます.  
  
<img width="600" alt="GettingStarted_Download" src="./docs/images/GettingStarted_12.png">

<details>
<summary>通信ができない場合</summary>
- Meridian consoleを起動した状態で, ESP32DevKitCを再起動してください.<br>
- 送信, 受信のIPアドレスを確認してください.特に3番目の番号など.<br>
- wifiルータが2.4Ghz対応で, 2.4Ghz用のSSIDに接続していることを確認してください.<br>
- config.hの内容を確認してください.<br>
- windowsの場合, firewall設定の変更が必要とされる場合があります.<br>
</details>
  
<br><hr>  



  
**PlatformIO の準備を待つ**  
1. 画面左端に**アリの顔のアイコン**（PlatformIO）が出るまで待ちます. 初回は PlatformIO の準備で数分かかることがあります（右下に進み具合が出ます）.  
2. アリのアイコンを押し, 「PROJECT TASKS」に `esp32dev` が出るまで待ちます.  
  
## 4. Config Editor で設定して ESP32 に書き込む  
まず **ESP32-DevKitC だけ**（ボードに挿さない状態）で動作を確かめます.  
  
1. ESP32-DevKitC を USB ケーブルで PC につなぎます.  
2. VS Code のアリのアイコン →「PROJECT TASKS」→ `esp32dev` → `Custom` → **`Open Config Editor`** を押します.  
   Chrome で Config Editor が開きます（ビルドを手伝うプログラム（helper）も一緒に起動します）.  
   OS でアニメーションを減らす設定（Ubuntu のアクセシビリティの「アニメーションを減らす」など）にしていると, 最初の演出は表示されません. 動作には関係ありません.
3. 画面上の「**Load Config**」を押し, `Meridian_LITE_for_ESP32` → `src` → `config.h` を選びます.  
   ブラウザにファイルの読み書きの許可を求められたら, 許可します. 隣の `keys.h` も一緒に読み込まれます（初めてで `keys.h` がないときは「New keys.h」を押して作ります）.
4. 画面上の「**Preset:**」で **`ESP32_TEST`** を選びます（下の「プリセットについて」）.
5. 「**keys.h Settings**」に WiFi の設定を入れます.
   - `WIFI_AP_SSID`: 2.4GHz のアクセスポイントの名前（SSID）
   - `WIFI_AP_PASS`: そのパスワード
   - `WIFI_SEND_IP`: この PC の IP アドレス. 横の「**My IP**」を押すと, 調べるためのコマンドが出ます（Windows: `ipconfig | findstr IPv4`, Mac: `ipconfig getifaddr en0`, Ubuntu: `hostname -I`）. ターミナルで実行して出た `192.168.…` を入れます.
6. 画面上の「**Save Config**」を押します. `config.h` が上書きされます. 「keys.h も保存しますか？」と出たら「**Save keys.h**」を押します.
7. 書き込みの欄で, 左の選択が ESP32 の種類に合っていることを確かめます（ESP32-WROOM-32 は `ESP32_DevKitC(WROOM-32E)`, ESP32-WROVER-E は `ESP32_DevKitC(WROVER-E)`）.
8. 「**Build & Write**」を押します. ビルドが終わるとポートを選ぶ画面が出るので, ESP32 のポートを選んで「接続」を押します.  
   （ポートの名前の例: Windows は `COM3` など, Mac は `cu.usbserial-…` / `cu.SLAB_USBtoUART`, Ubuntu は `ttyUSB0`）  
   初回のビルドは数分かかります. 書き込みが終わるまで待ちます.
9. 「**ESP32 IP (Serial)**」の「**Read**」を押します. ESP32 が再起動し, 起動時の表示から ESP32 の IP アドレス（例: `192.168.1.12`）を読み取って表示します.

<details>
<summary>書き込みがうまくいかないとき</summary>

- 「Build & Write」をもう一度押してみてください.
- 古い ESP32-DevKitC では, 書き込みが始まるときに ESP32 の **BOOT** ボタン（IO0）を押したままにすると書き込めることがあります.
- ポートが出ないときは, USB ケーブル（データ通信できるもの）と, USB シリアルのドライバ（CP210x / CH340）を確認してください.
- Ubuntu では, dialout グループに入ったあとログインし直したか確認してください.
</details>

## 5. ブラウザ版コンソールで通信を確かめる
1. Config Editor の画面上の「**Open Console**」を押します. 別のタブで `Meridian_console_lite.html` が開き, 「**Board IP**」に 4-9 で読んだ IP が入っています.  
   （入っていないときは, 4-9 の IP を手で入れます. `Network:` は `WIFI(DHCP)` のまま）
2. 「**Connect**」を押します.
3. 右の状態の表示が「**Receiving**」になり, Message の `FRAME PC: … BOARD: …` の数字が増え続け, **`100Hz` 前後**になれば通信できています.
4. `ESP32_TEST` では, ESP32 が L 系統 0 番（**L0**）にサインカーブの値を返すので, Axis Monitor の **L0** のスライダーが左右に動きます.

<details>
<summary>通信ができないとき</summary>

- 「Connect」で helper が起動しないと出たら, VS Code で `Open Console`（`esp32dev` → `Custom`）を一度実行してください.
- `keys.h` の `WIFI_SEND_IP` がこの PC の IP と合っているか確認してください（PC の IP は変わることがあります）. 直したら Save Config → Build & Write をやり直します.
- PC と ESP32 が同じアクセスポイント（同じネットワーク）につながっているか確認してください. ESP32 は 2.4GHz にしかつながりません.
- ファイアウォールで受信が止められていることがあります. セットアップ用スクリプトのファイアウォールの作業を実行してください.
- ESP32 の **EN** ボタンを押して再起動してみてください.
</details>

## 6. プリセットについて
Config Editor の「Preset:」で, よく使う設定をまとめて切り替えられます. 選んだら「Save Config」→「Build & Write」で ESP32 に反映します.

### ESP32_TEST（最初の動作確認）
ESP32-DevKitC だけで, 通信を確かめるための設定です. サーボは使いません.
- `MODE_ESP32_STANDALONE 1`: ボードに挿さずに動かす. サーボの代わりに, L0 にサインカーブの値を返す
- `MOUNT_SERVO_TYPE_L` / `_R`: `0`（サーボなし）
- `MOUNT_IMUAHRS NO_IMU`, `MOUNT_SD 0`, `MOUNT_PAD PC`（センサ・SD カード・リモコンなし）

### BOARD_TEST(One Servo)（ボードでサーボ 1 個を動かす）
ESP32_TEST で通信を確かめたら, ESP32-DevKitC を **Meridian Board -LITE-** に挿し, サーボを 1 個だけつないで動かします.

**ESP32_TEST からの違い**

| 項目 | ESP32_TEST | BOARD_TEST | 意味 |
|---|---|---|---|
| `MODE_ESP32_STANDALONE` | 1 | **0** | ボードに挿して, 本物のサーボを動かす |
| `MRD_BOARD_SERVO_IF` | 0 | **1** | ボードのサーボの回路. 1: SN74LXC1T45 版（現行）, 0: 旧 3 ステートバッファ版（R 系統のピンが違う. [docs/Meridian_Board_LITE_pinassign_20250407.png](docs/Meridian_Board_LITE_pinassign_20250407.png)） |
| `MOUNT_SERVO_TYPE_L` | 0 | **43** | L 系統のサーボの種類. 43 = KONDO ICS 3.5 / 3.6 |
| L 系統 0 番のスロット（`IXL_MT`） | なし | **43**（ID 0, 正転, トリム 0） | L0 にサーボを 1 個つなぐ |
| `SERVO_BAUDRATE_L` / `_R` | 115200 | **1250000** | ICS サーボの通信速度 |
| `SERVO_TIMEOUT_L` / `_R` | 4 | **2** | サーボの返事を待つ時間（ms） |
| `MONITOR_FRAME_DELAY` | 0 | **1** | 処理が遅れたときにシリアルに表示する |
| `CHECK_EEPROM_RW` | 1 | **0** | 起動時の EEPROM のページの表示をしない |

R 系統（`MOUNT_SERVO_TYPE_R`）は 0 のまま（使わない）です.

**つなぐもの**
- KONDO の ICS 3.5 / 3.6 のサーボ 1 個（KRS シリーズなど）. **ID を 0** にしておきます（ID は KONDO の ICS マネージャなどで設定します）.
- サーボはボードの **ICS_L**（L 系統）のコネクタにつなぎます.
- ボードの **12Vin** に, サーボに合った電源（KHR 付属のバッテリーや安定化電源など）をつなぎます. USB の電源だけではサーボは動かせません.
- 旧 3 ステートバッファ版のボードを使うときは, `MRD_BOARD_SERVO_IF` を `0` にしてから Save Config します.

**動かしかた**
1. ボードの電源を入れ, 4 の 6〜9（Save Config → Build & Write → Read）を行い, 5 のとおり Connect します.
2. コンソールの「**Power**」にチェックを入れると, サーボに力が入ります（そのときの角度を保ちます）.
3. 「**Demo**」にチェックを入れると, L0 のサーボが ±30° 程度で往復します.  
   スライダーで動かしたいときは, Demo を外して「**Enable**」にチェックを入れ, Axis Monitor の **L0** のスライダーを動かします.
4. 終わったら「Power」のチェックを外します（サーボの力が抜けます）.

### KHR_3HV（KHR-3HV に載せる）
近藤科学の二足ロボット **KHR-3HV** に Meridian Board -LITE- を載せたときの設定です. BOARD_TEST との主な違いは次のとおりです.
- L 系統・R 系統とも ICS サーボ（`MOUNT_SERVO_TYPE_L` / `_R` = 43）で, 各関節のスロットが登録されています
- 9 軸センサ BNO055（`MOUNT_IMUAHRS BNO055_AHRS`）と SD カード（`MOUNT_SD 1`）を使います
- `EEPROM_LOAD 1`: コンソールで保存したサーボの設定（トリムなど）を起動時に読み込みます

組み立てやサーボの ID・回転方向・トリムの調整は, 後ろの「Getting started 2（旧版・修正予定）」と, コンソールの「Trim」を参照してください.

<br><hr>  

# ROS版デモを実行する  
Meridian_TWINとUnityを連携させることができます.  
下記のリポジトリより「ROS版デモを実行する」をお試しください.  
[https://github.com/Ninagawa123/Meridian_TWIN/tree/main](https://github.com/Ninagawa123/Meridian_TWIN/tree/main)  
  
# リモコンの使用方法  
**KRR-5FH/KRC5-FH**  
config.hにて「#define MOUNT_PAD KRR5FH」と設定してボードにアップロードします.  
受信機のKRR-5FHはボードの**R系統に接続**します. KRC-5FHのペアリングは製品の説明書の通りです.  
受信信号はMeridianに格納されるので, Meridian_console.pyでボタンの受信状況が確認できます.  
  
**WIIリモコン**  
wiiリモコンはおまけ機能です. (Meridianの通信速度が若干低下します.)  
config.hにて「#define MOUNT_PAD WIIMOTE」と設定してボードにアップロードします.  
起動直後にWiiリモコンの1,2ボタンを両押しするとペアリングが確立します.ヌンチャクのレバーも左側のアナログ十字スティックとして機能します.  
また, HOMEボタンがアナログスティックのキャリブレーション（リセット）として機能します.  
  
# バージョン更新履歴  

### 2026.11.03 v1.4.0  
htmlでのConfig.h編集に対応.  
各メーカーのサーボに対応.  
その他, v1.2.0の要素を導入.  

### 2026.04.26 v1.1.1  
Hotfixをマージ.  

### 2025.06.14 v1.1.1  
WiFi固定IP, 有線LANに対応しました.  
トリムモードに対応しました.  
  
### 2024.08.18 v1.1.1  
コードをモジュールに分割し, Meridian_TWIN v1.1.0 と同等の構成にしました.  
命名規則を導入し, 大規模なリファクタリングを行いました.  
コードについて, Meridian_TWIN v1.1.1 との共通部分を増やしました.  
  
### 2024.08.19 v1.0.2  
大幅なリファクタリングを施したv1.1.1のリリースにあたり, 旧版の最新版をv1.0.2 としました.  
  
### 2023.09.15 v1.0.1  
\#define ESP32_STDALONE 0 をconfig.hに追加し, 値を1に設定することでESP32単体で通信テストが行えるようにしました.
その際, サーボ値は調べず, 代わりにL0番のサーボ値として+-30度のサインカーブを代入しつづけます. 
  
# トラブルシューティング    
  
## BNO055でデータが取得できない!  
**原因: プルアップが必要です**  
BNO_055とのI2C通信がうまくいかない場合は, 写真のように10kΩ程度の抵抗でプルアップすることでI2Cの通信品質が改善する場合があります.  
<img width="400" alt="pullup" src="./docs/images/pullup.jpg">  
  
## L系統のサーボが全部反応しない！（ESP32-WROVER-Eの場合）
ESP32DevKitCでも, マイコンがESP32-WROVER-Eの場合, PINの16,17が内部使用となっておりユーザーが利用できません.  
以下のESP32DevKitCおよびボードの改造, コードの修正で対応可能です.(2025.08.23)  

##### WROVER修正 STEP 1  
ピンの入れ替えが必要になります.  
まず、ESP32DevKitC(WROVER版)のPIN16, PIN17を抜く,もしくは切断します.  
ピンははんだごての熱でぬけやすくなります.  
硬くて厚い板状のもののカド等に該当のピンの足を乗せ, はんだごてを当てたままボードをグッと押し下げると, ピンをボード上面から抜くことができると思います.  
十分に気をつけて作業してください.    

<img width=400 alt="lite_pinassign" src="./docs/images/GettingStarted_16.png">  

##### WROVER修正 STEP 2  
ボードのPIN16, PIN17に該当する箇所に, PIN13,PIN14をそれぞれ接続します.
図を参考に, ボード背面で配線を行ってください.  

<img width=400 alt="lite_pinassign" src="./docs/images/GettingStarted_17.png">  


##### WROVER修正 STEP 3  
コード上でピンアサインを修正します.  
「platformio.ini」ファイルのピンアサイン設定箇所を下記のように変更します.  
```
build_flags =
	-D CORE_DEBUG_LEVEL=ARDUHAL_LOG_LEVEL_NONE
	-D TX1=27
	-D RX1=32
#	-D TX2=17
#	-D RX2=16
	-D TX2=14
	-D RX2=13
```

##### WROVER修正 STEP 4  
ESP32DevKitCをボードを装着し, コードをを書き込みます.  
再起動すると, サーボが接続されていれば正しく通信が行われるはずです.  
  
## その他の情報    
コードの命名規則はLLVM準拠とし, 内容を "Meridian_LITE_for_ESP32/.clang-format" ファイルにコメントしています.    
フローチャートもDocsにて公開していますので改造の際にご利用ください.      
ライブラリの関数や変数表など, システムの詳細については以下のサイトがあります.  
[https://ninagawa123.github.io/Meridian_info/](https://ninagawa123.github.io/Meridian_info/)  

<details>
<summary>ファイル構造</summary>
  Meridian_LITE_for_ESP32<br>
│<br>
├── lib<br>
│   ├── IcsClass_V210  // KONDOサーボのライブラリ<br>
│   ├── wiimote        // WIIリモコンのライブラリ<br>
│   └── gs2d           // 今後対応予定のサーボライブラリ<br>
│<br>
├── src<br>
│   ├── config.h       // Meridianの主なconfig設定<br>
│   ├── keys.h         // wifiのSSIDやパスワード<br>
│   ├── main.cpp       // メインプログラム<br>
│   ├── main.h         // メインプログラムのヘッダファイル<br>
│   │<br>
│   ├── mrd_eeprom.h   // EEPROM関連<br>
│   ├── mrd_move.h     // モーション設定<br>
│   ├── mrd_disp.h     // メッセージ関連<br>
│   ├── mrd_bt_pad.h   // リモコンパッド関連<br>
│   ├── mrd_sd.h       // SDメモリ関連<br>
│   ├── mrd_servo.h    // サーボ処理（各プロトコル層の振り分け）<br>
│   ├── mrd_wifi.h     // WiFi関連<br>
│   ├── mrd_wire0.h    // I2C関連<br>
│   ├── mrd_util.h     // 細かい関数<br>
│   └── mrd_module     // モジュールディレクトリ<br>
│       ├── mv_firstIK.h    // 簡易IK関連（未定義）<br>
│       ├── mv_motionplay.h // モーション再生（未定義）<br>
│       ├── sv_base.h       // サーボ通信の土台（半二重UART・送受信・ステッパー・共通部品）<br>
│       ├── sv_dxl2.h       // ダイナミクセル制御（未定義）<br>
│       ├── sv_ftbrx.h      // 双葉サーボ制御（未定義）<br>
│       ├── sv_ftc.h        // Feetechサーボ制御（未定義）<br>
│       └── sv_ics.h        // KONDOサーボ制御  <br>
│<br>
├── .clang-format  // VSCODEでのコードフォーマット設定ファイル<br>
└── platformio.ini<br>
</details>

<details>
<summary>フローチャート</summary>
<img width="600" alt="Meridian_Lite_flowchart" src="./docs/images/Meridian_Lite_flowchart_v1.4.0.png">
</details>


<br><hr>  

# 旧版の説明（修正予定）
以下は以前の Getting started です. 新しい手順は冒頭の「Getting Started」を見てください.

# Getting started 1（旧版・修正予定）
  
まず, ESP32DevKitC のみを使用した最小限の構成で動作確認を行います.  
  
## 導入の前提となる知識  
Meridian_LITEの動作確認にあたり,  
- Arduinoを使った電子工作の経験 (LチカレベルでOK)  
- pythonのコードを実行した経験 (コーディングの知識は不要)  
  
など, ごく初歩的な前提知識が必要となります.  
もしわからない部分がある方はこの機会にぜひ入門書や入門動画などで情報を得てください.  
それ以外の部分はなるべく全て解説するようにします.  
    
## 動作テスト用の準備物
- [ESP32-DevKitC](https://www.espressif.com/en/products/devkits/esp32-devkitc/overview) (マイコンボード, ([Espressifの正規品](https://www.espressif.com/en/products/devkits/esp32-devkitc/overview)を使用してください.　 v1.4.0 からESP32-WROOM-32に加えESP32-WROVER-Eに対応しました. )  
- WiFi付きPC (Windows, Mac, Ubuntu のいずれか)  
- WiFiアクセスポイント (2.4Ghz通信対応)  
- USBケーブル (ESP32devkitCとPCを接続するためのもの)  
- [PlatformIO](https://platformio.org/) 開発およびボード書き込み用のアプリケーション  
- python環境  

<img width=500 alt="lite_pinassign" src="./docs/images/GettingStarted_15.png">  

  
## PlatformIOのインストール  
ご利用の環境に合わせてPlatformIOをインストールします.  
参考URL:  
https://qiita.com/JotaroS/items/1930f156aab953194c9a  
https://platformio.org/  
  
## ESP32-DevKitC開発環境の導入
PlatformIOを起動し, 「Platformes」の検索窓で「ESP32」を検索します.  
  
<img width="300" alt="GettingStarted_1" src="./docs/images/GettingStarted_1.png">
  
「Espressif 32」が見つかるので, バージョン「7.1.3」をインストールします.      
## ファイルをDLする  
<img width="400" alt="GettingStarted_Download" src="./docs/images/GettingStarted_Download.png">
このサイトの右上の「Code」からzip形式などを選択してDLして適切な場所に解凍します.   
(もちろんgit cloneなどでもかまいません)  

## ワークスペースを開く  
VSCodeのファイルメニューから「ファイルでワークスペースをフォルダを開く...」を選択し, 先ほど準備したMeridian_LITE(Meridian_LITE-main)の中にある「Meridian_LITE_for_ESP32」→「Meridian_LITE_for_ESP32.code-workspace」を開きます.  
必要なライブラリはファイルを開く際にVSCode上で自動でインストールされます.  



Tips : 制限モード(VSCodeの画面上部に注意書きとリンクが現れる)の場合は「Manage」リンクから制限を解除することでPlatfromIOが導入されます.  
    
### keys.hの修正  
keys.h内の  

```
#define AP_SSID "xxxxxx"             // アクセスポイントのAP_SSID  
#define AP_PASS "xxxxxx"             // アクセスポイントのパスワード  
#define SEND_IP "192.168.1.xx"       // 送り先のPCのIPアドレス（PCのIPアドレスを調べておく）  
```
  
の部分について, 接続するWiFiの**2.4GhzのアクセスポイントのSSID**と**パスワード**を設定します.  
(※ESP32-DevKitCは5Ghzには対応してません)  
また, **通信相手となるPCのIPアドレス** も設定します.  
<details>
<summary>PCのIPアドレスの調べ方</summary>
windows : ターミナルを開いてipconfigコマンド<br>
ubuntu : ターミナルでip aコマンド<br>
mac : 画面右上のwifiアイコンから"ネットワーク"環境設定...<br>
で確認できます.  
</details>

<details>
<summary>通信速度を向上する</summary>
PCの接続先も5Ghz帯ではなく2.4Ghz帯に接続することで、Meridian通信の品質が向上する場合があります.<br>
wifiルーター内で5Ghzから2.4Ghzに変換するわずかな時間をカットできるためです.  
</details>

### config.hの修正  
ESP32-DevKitC単独動作テスト用に, config.hの設定を下記のように書き換えます.  
  
```config.h:102行目付近
...
// 各種ハードウェアのマウント有無
#define MOUNT_SD      0      // SDカードリーダーの有無 (0:なし, 1:あり)
#define MOUNT_IMUAHRS NO_IMU // IMU/AHRSの搭載 NO_IMU, MPU6050_IMU, MPU9250_IMU, BNO055_AHRS, LSM6DSV16X_IMU
#define MOUNT_PAD     PC     // ジョイパッドの搭載 PC, KRR5FH, WIIMOTE (MERIMOTE, BLUERETRO はLITE未対応. PCからの値をそのまま使う)

// 動作モード
#define MODE_ESP32_STANDALONE 1 // ESP32をボードに挿さず動作確認（0:NO, 1:YES）
#define MODE_UDP_RECEIVE      1 // PCからのデータ受信（0:OFF, 1:ON, 通常は1）
#define MODE_UDP_SEND         1 // PCへのデータ送信（0:OFF, 1:ON, 通常は1）
...
```
  
## ビルドの確認とESP32-DevKitCへのアップロード（書き込み）  

### ビルドの確認
VSCodeの画面左下の**チェックマークのボタン**を押すと, ビルドが行われます.  
押下して「====== [SUCCESS] Took x.xx seconds」と表示されればビルド成功です.  
  
<img width="600" alt="GettingStarted_9" src="./docs/images/GettingStarted_9.png">
  
### ESP32-DevKitCへのアップロード
PCとESP32-DevKitCをUSBケーブルで接続し, チェックマークの隣の**矢印ボタン**を押すと必要なコードがESP32にアップロードされます.  
  
<details>
<summary>ESP32へのアップロードがうまくいかない場合</summary>
アップロードが失敗する場合でも, 何度か行うことで成功する場合があるので試してみてください.<br>
旧式のESP32DeckitCの場合, アップロード開始時にENボタンを押すことでうまくいく場合もあります. <br>
また, ESP32DeckitCのENとGNDの間に10uFのセラミックコンデンサを入れると, ENボタンを押さずとも書き込みができるようになる場合があります.<br>
</details>
  
### ESP32-DevKitCのIPアドレス確認  
VSCodeの画面左下の**コンセントマークのボタン**もしくは「ターミナル」のタブで, シリアルモニタを開きます.  
ESP32-DevKitC本体の**ENボタン**を押すと, ESP32が再起動し, 下記のようなメッセージが表示されます.  
  
```
...
WiFi connecting to => ********
WiFi successfully connected.
PC's IP address target => 192.168.**.**
ESP32's IP address => 192.168.xx.xx

-) Meridian -LITE- system on ESP32 now flows. (-
```
ここで**ESP32's IP address**の番号を書き留めておきます.  
(見逃した場合はESP32をリセットすればまた表示されます.)  
  


# Getting started 2（旧版・修正予定）
近藤科学の小型二足ロボットキット**KHR-3HV**へのMeridian Board搭載を例に, 導入方法を説明します.  
  
## KHR-3HVのMeridian動作テストの準備物
- 前述の動作テスト用の準備物
- [KHR-3HV](https://kondo-robot.com/product-category/robot/khrseries)本体
- 電源(KHR付属バッテリー, 安定化電源等)
- Meridian Board - LITE -
  
## Meridian Board - LITE - について  
<img width="400" alt="lite_pinassign" src="./docs/images/Meridian_LITE_Board.png">  
  
"Meridian board -LITE-" はサーボ制御用の半二重通信回路2系統とSPI,I2Cなどの基本的な入出力ピンを備えたボードです. ESP32DevKitCを搭載し, サーボやセンサーを接続して使用します.  
  
### ボードの制作もしくは入手の方法　　
- [回路図を公開](docs/Meridian_Board_LITE_schema.pdf)しており, 自作することが可能です.  
- 完成品ボードの頒布もあります. [https://1985b.booth.pm/](https://1985b.booth.pm/)
- より処理が高速でIOポートの多い[TWIN版はこちらです](https://github.com/Ninagawa123/Meridian_TWIN).
    
## Board と ESP32DevKitCのドッキング  

<img width="400" alt="GettingStarted_Download" src="./docs/images/GettingStarted_13.png">

上図のようにESP32DevkitCのUSBコネクタがMeridian -LITE-のロゴ側を向くように搭載してください.  
ボードとPCの接続は, ESP32DevkitCのUSBをそのまま使用します.    
  
## ピンアサイン    
<img width="800" alt="lite_pinassign" src="./docs/Meridian_Board_LITE_pinassign_20250407.png">
ピンアサインは上記の通りです. <br>
IOがESP32DevkitCのピン番号に該当しています.<br>  
またSPIやSDカードを使用しない場合は, アサインされたピンをGNDと組み合わせるなどで他の役割を与えることもできます.<br>   
Fとなっている箇所は未接続のピンとなっています. ESP32DevkitCのデータシート等を参考に背面で好きな箇所と導線をはんだ付けすることで自由に機能を与えることができます.<br>  
<br>  
特にサーボコネクタを逆やズラして刺すと半二重回路に負荷がかかりボード上のICが一発で壊れます. 接続は十分ご注意ください.<br>  
    
## KHR-3HVへのマウントと機能拡張  
<img width="400" alt="Mount_KHR37" src="./docs/images/Meridian_LITE_Mount_KHR3.png">

上図のようにKHR-3HVのランドセルに本体無改造で固定することができます.<br>  
ランドセルとボードの間に1~2mm程度のスペーサーを入れると, ボード底面の干渉を回避できます.<br>  
ピンアサイン図を参考に, サーボコネクタを接続してください.<br>  
サーボの信号線（コネクタの羽）が内側を向くように接続してください.<br>  
電源ケーブルについては, 初回のテスト時は接続不要です.(USB経由の5Vで動作します)<br>  
  
<details>
<summary>周辺機器の拡張について</summary>
<b>SDカード:</b><br>
秋月電子で販売のSDカードホルダ[AE-MICRO-SD-DIP]をSPI端子にそのまま接続することができます. その場合は, SDカードホルダ側にメスのピンヘッダを取り付けてください.<br>
<b>９軸センサ:</b><br>
秋月で販売のBNO055[AE-BNO055-BO]をI2Cに接続することを標準としています.<br>
<b>リモコン:</b><br>
またリモコン受信機KRR-5FHも内臓できます. 左下のビス穴のみを使いた簡易固定ができます.<br>
蓋もギリギリですが閉じることができます.<br>
Wiiリモコンにも対応しており, config.hの#define MOUNT_PAD WIIMOTEと設定変更することですぐに使うことができます.<br>
</details>
  
## 設定変更とESP32-DevKitCへのアップロード   

### config.hの修正  
config.hの内容について, お手持ちのKHR-3HVの状況にあわせ適度に更新してください.  
meridian_config_editor.htmlのPreset:KHR-3HVにはき22軸版の基本的な値が設定されています.  
  
また, 設定の内容については, コード内にコメントを記しています.  
主な修正点は下記の通りです.  
  
```  
...
// 各種ハードウェアのマウント有無
#define MOUNT_SD      0      // SDカードリーダーの有無 (0:なし, 1:あり)
#define MOUNT_IMUAHRS NO_IMU // IMU/AHRSの搭載 NO_IMU, MPU6050_IMU, MPU9250_IMU, BNO055_AHRS, LSM6DSV16X_IMU
#define MOUNT_PAD     KRR5FH // ジョイパッドの搭載 PC, KRR5FH, WIIMOTE (MERIMOTE, BLUERETRO はLITE未対応. PCからの値をそのまま使う)

// 動作モード
#define MODE_ESP32_STANDALONE 0 // ESP32をボードに挿さず動作確認（0:NO, 1:YES）
#define MRD_BOARD_SERVO_IF    1 // ボードのサーボUART回路（0:3ステートバッファ版, 1:SN74LXC1T45版）
#define MODE_UDP_RECEIVE      1 // PCからのデータ受信（0:OFF, 1:ON, 通常は1）
#define MODE_UDP_SEND         1 // PCへのデータ送信（0:OFF, 1:ON, 通常は1）
...

// 各サーボ系統の最大サーボマウント数
#define IXL_MAX 15 // L系統の最大サーボ数. 標準は15.
#define IXR_MAX 15 // R系統の最大サーボ数. 標準は15.

// L系統のサーボのマウントの設定
int IXL_MT[IXL_MAX] = {... // サーボを設定している箇所に43, それ以外は0を設定.

// R系統のサーボのマウントの設定
int IXR_MT[IXR_MAX] = {... // サーボを設定している箇所に43, それ以外は0を設定.  
...

```

### ボードの版と通信まわりの設定（v1.4.0）
- `MRD_BOARD_SERVO_IF`: お使いのボードの回路に合わせます. `1`（既定）は SN74LXC1T45 版（R系統 TX=14 / RX=13, 受信中は TX の出力を切る）, `0` は旧3ステートバッファ版（R系統 TX=17 / RX=16）. 送信エコーの有無はどちらも起動時に自動判定します. `0` は GPIO16/17 を使うため, env `esp32wrover`（PSRAM付き）ではビルドエラーになります.
- `PIN_RESET_LAN`: W5500 のリセットは配線なし（`-1`）が既定です. 配線した場合は空きの GPIO を設定してください（14 は SN74LXC1T45 版の R系統 TX と重なります）.
- `UDP_FAILSAFE_MS`: `0`（既定）で無効. 1以上にすると, PCから正しいフレームがその時間（ms）届かないとき全サーボのコマンドを 0（脱力）にし, 届けば元に戻ります.
- WiFi はボードが `WIFI_SEND_IP` から届いたパケットだけを受け付けます. 受信バッファに溜まったフレームは捨てずに, 届いた順に1フレームに1つずつ読みます（重複や遅れて届いた古いフレームはシーケンス番号で見分けて使いません）. 起動時に WiFi につながらなくても動作を続け, 数秒ごとに再接続を試みます（切れている間はエラーLEDが点灯）.
- フレームの処理が `FRAME_DURATION` 内に終わらなかったときは, 返信のエラービット 11 を立ててエラーLEDを点灯し, 遅れた分は次のフレームで取り戻します（`MONITOR_FRAME_DELAY 1` で遅れをシリアルに表示）.
- EEPROM は 16 ページ（`EEPROM_SIZE 2880`）. コンソールの EEPROM パネルからページの読み出し（10200+p）, 書き込み（10300+p）, ボードの再起動（10400）ができます. **`EEPROM_SET 1` にすると起動のたびに P0〜P2 を config.h の値で書き直します（既定は `EEPROM_SET 0`. 保存した値を起動後も使うには `EEPROM_SET 0`, `EEPROM_LOAD 1`）.** 詳しくは [docs/EEPROM_LAYOUT.md](docs/EEPROM_LAYOUT.md) の「0. LITE 1.4.0 のファームの実装」.

### ESP32-DevKitCへのアップロード
PCとボードをUSBで接続し, 内容をマイコンにアップロードしてください.  
USB経由で給電されシリアルモニタに起動時のステータスがメッセージとして表示されます.  
これでボード側の準備が整いました.  

## Meridian consoleの起動  
先ほどと同様に, Meridian consoleを起動してください.  
  
### 通信の確認  
通信が始まると,画面下部の **PCframe**と**BOARDframe**がカウントアップされ, **99~100Hz**の表記があれば通信成功です.  
     
<img width="600" alt="Meridian_console_py" src="./docs/images/GettingStarted_14.png">  
  
今回はサーボを接続していますが, 初期状態では全サーボがトルクオフです.  
ロボットの関節を手で動かすと, 現在の角度がMeridian consoleのスライダーに反映されます.  
  
<details>
<summary>動作がおかしい時</summary>
<b>通信速度が100Hzにならない : </b><br>
・WiFiルーターが近くにあることを確認してください.<br>
・サーボが多すぎる場合に, 通信速度が100Hzに届かない場合があります.サーボ線や電源供給を確かめてください.<br>
・KHR-3HVの場合, 応答しないサーボが1つでもあると通信速度が大きく低下します.<br>
・サーボの通信速度が遅かったり, 接続するサーボが多すぎても100Hzを達成できない場合があります.<br>
・サーボのマウント設定を左右1個ずつにするなども試してみてください.<br>
・WIIリモコンを接続した際にも速度が低下します.これらは仕様です.<br>
<br>
<b>サーボの値がすごく暴れる : </b><br>
・サーボケーブルが長すぎると通信が安定しません.<br>
<br>
<b>L系統もしくはR系統しか動かない :  </b><br>
・半二重回路が故障している可能性があります.<br>
・PlatformIO.iniでのピン設定が反映されていない可能性があります.<br>
<br>
<b>一部のサーボが反応しない : </b><br>
なんらかの原因でサーボがファクトリーリセットなどを起こし, IDが0に書き変わったり, 通信設定が変更になってしまう場合があります.<br>  
該当のサーボが反応しなくなるだけでなく, トルクが勝手にオンになったり, ID競合により他のサーボまで誤動作することもあります.<br>
config.hで該当のサーボマウントを0に設定して再起動し, 問題箇所を特定してください.<br>
<br>
<b>電源を入れる順番によってサーボの値が読めない : </b><br>
ボードの電源を先に入れ, あとからサーボの電源を入れたときに, サーボの値が読めなくなる場合があります.<br>
その場合は, サーボの電源を先に入れるか, サーボの電源を入れたあとでESP32のリセット（EN）ボタンを押してください.<br>
(5V給電では通信が動作しないサーボがあるため, サーボ用の電源をボードと別に用意する場合の注意です.)<br>
<br>
<b>PC連携時に数%の通信エラーが出る :  </b><br>
原因１: 仕様の範囲内<br>
特にサーボとのシリアル通信はESP32のスピードの限界ギリギリで動作しています.<br>
数秒に1フレーム程度のエラーが1%未満発生する場合がありますが, 正常な動作で, これをソフトウェア的に補完しています.<br>
原因２: サーボへの電力供給不足<br>
サーボへの電源供給が不足していると, サーボとの通信が不安定になります. その場合はサーボに正しく電力を供給してください.<br>
USBポートからの電力供給でもサーボが反応する場合もありますが, 反応しないサーボも多いです.<br>
原因３: ボードの加熱<br>
ESP32が発熱しすぎた場合も誤動作の原因となります.<br>  
ESP32にヒートシンクをつけるのもよいですし, 扇風機で風を当てるのも効果的です.<br>
原因４: ESP32へのBTリモコン接続<br>
おまけ機能でWIIリモコンのESP32接続に対応していますが, 数%のエラーが発生します.(現時点での正常動作です.どなたか改善を!)<br>
<br>
<b>ESP32が不定期にリセットする :  </b><br>
一時的な電力不足などにより使用中に強制リセットがかかる場合があります. ボードに十分な電力を供給してください.<br>  
サーボの電量をボードの通信用USBケーブルから供給している場合は, サーボをトルクオンすることは難しいでしょう.<br>
ボードのESP32の電源ソースにコンデンサを追加することでも, 電力不足によるリセットを軽減することができます.<br>
</details>

## サーボの設定の調整  
全てのサーボをオンにすると, USB給電の場合はおそらく電力不足となりますのでご注意ください.  
サーボの初期位置などが未設定であるため, 起動時に関節があらぬ方向に回転し, 大きな負荷がかかる可能性がありますので注意してください.  
初期位置の調整後, ロボットを吊るした状態などモーターへの負荷がほとんどない場合であれば, 全サーボオンが可能な場合があります.  
  
ID紐付け, 回転方向・トリム調整は[Meridan_console](https://github.com/Ninagawa123/Meridian_console)で行うことができます.  
設定方法は[Meridan_consoleのREADME](https://github.com/Ninagawa123/Meridian_console)に記載しています.  
  
[![dance](https://img.youtube.com/vi/Wfc9j4Pmr3E/0.jpg)](https://www.youtube.com/watch?v=Wfc9j4Pmr3E)  
  
サーボ設定が済んだ上で, ボードに電源を接続し, Meridian consoleからdemoを実行すると, 100Hz更新のヌルヌルとしたダンスを披露します.  
    

<br><hr>  

## ライセンス

MIT License（[LICENSE](LICENSE)）. `Meridian_LITE_for_ESP32/lib/` の各ライブラリは, それぞれのライセンスに従います. 
