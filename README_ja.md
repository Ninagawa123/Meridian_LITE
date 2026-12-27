[English](README.md) | **日本語**

# Meridian_LITE v1.4.0

Meridian_LITEは, ロボットのリアルタイムなデジタルツイン化を実現するMeridian flow systemの一部です.  
センサーやサーボを制御しながら, ロボットの状態情報を100Hzの頻度でPC等のデバイスと共有することができます.  
つまり, ロボット実機の動きとPC上の仮想ロボットを完全に連動させることができます.  
ESP32等のwifi付きマイコンボードに当リポジトリのファイルを書き込み, ロボットに搭載して使用します.  
  
<img width="100%" alt="Meridian flow system lite" src="https://raw.githubusercontent.com/Ninagawa123/Meridian_LITE/main/docs/images/Meridian_flowsystem_lite.png">

## Meridian flow system : ハードウェア, ソフトウェアを連携

システムの中核は[**Meridim90**](https://ninagawa123.github.io/Meridian_info/#Protocol/Meridim90/overview90/) というコンパクトで汎用的なデータ配列です.
このデータ配列が中間プロトコルとしてデバイス間を高速に循環することで, リアルタイムな状態データの共有を実現します.  
Meridim90を介在させることにより, メーカーやプロトコルの異なる複数のコマンドサーボやセンサなどのハードウェア, Mujoco, ROSなど既存のさまざまな開発環境やシミュレータなどのソフトウェアが自在に共存, 連携できるようになるのが大きな強みです.  
Meridim配列を扱うシステム全体を総称したものがMeridian flow system, 略称Meridianです.  

[![sync](https://img.youtube.com/vi/4ymSV_Dot-U/0.jpg)](https://www.youtube.com/watch?v=4ymSV_Dot-U)

当リポジトリのMeridian_LITE は, その ESP32（ESP32-DevKitC）版です.  
Meridianはオープンソースプロジェクトとして2021年に開始し, 現在も様々なハードウェア, ソフトウェアへの対応を進めています.

<br><hr>  

# Quick Start
動作を確実に成功させるまでの手順を説明します.  

- セットアップ用スクリプトをクリックして開発環境を整え  
- Chromeブラウザから設定およびESP32への書き込みを行い  
- ESP32とPCの通信確立を確かめる  
  
までがクイックスタートです.  
Windows / Mac / Ubuntu で手順はほぼ同じです. OS ごとに違うところだけ分けて書いています.
<br><br>
  
## 0. 用意するもの
- [ESP32-DevKitC](https://www.espressif.com/en/products/devkits/esp32-devkitc/overview)（ESP32-WROOM-32 / ESP32-WROVER-E）  
- データ通信のできる USB ケーブル（充電専用のケーブルでは書き込めません）  
- WiFi につながる PC（Windows 10 / 11, macOS, Ubuntu 22.04 / 24.04）  
- **2.4GHz** の WiFi アクセスポイント（ESP32 は 5GHz にはつながりません）  
- [Google Chrome](https://www.google.com/chrome/)（Windows は Edge でも可）. ESP32 への書き込みに使います  
- [Visual Studio Code](https://code.visualstudio.com/)（VS Code）. Windows は当スクリプトからもインストールできます  
  <br>
  <img width=400 alt="lite_pinassign" src="./docs/images/GettingStarted_15.png">  
  <br><br>
  
## 1. ファイルをダウンロードする
このページ右上の「Code」→「Download ZIP」でダウンロードし, わかりやすい場所に展開します.  
（もちろん 'git clone' でDLしてもOKです）  
  
<ul>
<details>
<summary>参考）展開したフォルダ（以下「Meridian_LITE フォルダ」）に入っているファイル</summary>
<ul>

```
Meridian_LITE フォルダ
├── setup_windows.bat    // Windows 用セットアップ
├── setup_mac.command    // Mac 用セットアップ
├── setup_ubuntu.sh      // Ubuntu 用セットアップ
├── meridian_config_editor.html // ブラウザ版の設定画面（Config Editor）
├── meridian_console_lite.html  // ブラウザ版のPC送受信コンソール
├── Meridian_LITE_for_ESP32     // ESP32 のプログラム（config.h, keys.h など）
└── その他 ReadMe,ReadMe_ja, vendor, docs, LICENSE
```

</ul>
</details>
</ul>
<br>
  
## 2. セットアップ用スクリプトを開始する

関連するツール類をまとめて導入します. PlatformIO（ESP32 のビルドと書き込みに使う道具）や, ESP32 用のツール・ライブラリなどが入ります. 


### ▪️ Windows

`setup_windows.bat` をダブルクリックします. 

### ▪️ Mac

setup_mac.commandを`bash setup_mac.command`としてターミナルで実行します.  
(※setup_mac.commandはダブルクリックでは開かないこと.)

<ul>
<details>
<summary>Mac の注意点</summary>
<ul>

スクリプトはダブルクリックせず, ターミナルから起動してください.  
ターミナルを開き, `bash `（最後に空白）と入力してから, `setup_mac.command` をターミナルにドラッグ＆ドロップし, Enter を押せば実行できます.  
  

ダブルクリックすると「ファイル“setup_mac.command”は, 適切なアクセス権限がないために実行できません」や「開発元を確認できないため開けません」と表示されることがあります.  
その場合は「OK」を押し, ターミナルから起動し直してください. `bash` で起動すれば, 実行権限がなくても動きます.

</ul>
</details>
</ul>

### ▪️ Ubuntu

setup_ubuntu.shを`bash setup_ubuntu.sh`としてターミナルで実行します.  

<ul>
<details>
<summary>Ubuntu の注意点</summary>
<ul>

端末を開き, `bash `（最後に空白）と入力してから, `setup_ubuntu.sh` を端末にドラッグ＆ドロップし, Enter を押します. 

「zenity がありません」と表示されたら, 次を実行してからセットアップをやり直してください. 

```bash
sudo apt install zenity
```

「dialout グループ」を追加した場合は, 一度ログアウトしてからログインし直してください. USB で書き込めるようになります.

</ul>
</details>
</ul>
<br>
  
## 3. セットアップ実行中の操作（Mac, Win, Ubuntu 共通）

1. 最初に表示する言語（日本語 / English）を選びます. 
2. 作業の一覧（チェックリスト）が表示されます. 最初からチェックが入っている作業はそのままにして実行します. ［済］は終わっている作業です. 
3. 一番下の「**最後に VS Code でプロジェクトを開く**」にもチェックを入れます. 
4. 途中で確認ダイアログが出たら「実行する」を押します.  
ファイアウォールなど管理者権限が必要な作業では, パスワードや Windows の確認画面が表示されます. 
5. 「ESP32 のツールとライブラリ」のダウンロードには数分〜十数分かかります. 進捗バーが動いている間は待ちます. 
6. 最後に結果の一覧が表示されます. すべて「✔」なら完了です.  
「✗」がある場合は, 同じフォルダのログ（`setup_windows.log` / `setup_mac.log` / `setup_ubuntu.log`）を確認し, スクリプトをもう一度実行します. 何度実行しても安全です. 

<ul>
<details>
<summary>ValkeyおよびGarnet（上級者向け）</summary>  
<ul>

Meridianではアプリ間でデータを連携するため, PCメモリ上にデータベースを展開するValkey(WinではGarnet)を使用します.  
チェックリストの「Valkey を起動する」で起動できます.  
Windows では Valkey の代わりに「Garnet を起動する」を選びます. この項目は最初はチェックが入っていません.  

    
Valkey が入っていない場合は, 先にインストールが必要です.

- **Mac**: Homebrew（`brew install valkey`）
- **Ubuntu 24.04 以降**: apt（`sudo apt install valkey-server valkey-tools`）
- **Windows**: winget（`winget install Microsoft.Garnet.DN8`）.  
Windows には Valkey同等の [Garnet](https://github.com/microsoft/garnet) を使います. チェックリストの「Garnet を入れて起動する（winget）」を選ぶと, インストールから起動まで行えます.

すべてポートは 6379 で共通です.
PC を再起動すると Valkey / Garnet は停止します. その場合は, 後述のConsoleから再起動できます.

</ul>
</details>
</ul>
<br>
  
## 4. VS Code の制限モードを解除する（重要）  

スクリプトの最後で VS Code が `Meridian_LITE_for_ESP32` フォルダを開きます.  
  
VS Code は, 初めて開いたフォルダを「**制限モード**」（Restricted Mode）で開きます.   
**制限モードのままでは PlatformIO が動かない**　ため, ここで制限モードを解除する必要があります.  

<ul>
<details>
<summary>制限モードの解除方法</summary>  
<ul>

次のどちらかで解除します.

**A. 確認の画面が出たとき（初めて開いたとき）**  
「このフォルダー内のファイルの作成者を信頼しますか?」（Do you trust the authors of the files in this folder?）と出たら,  
→「**はい, 作成者を信頼します**」（Yes, I trust the authors）を押します.  
（「いいえ, 制限モードで続行します」を押してしまったときは B へ）

**B. すでに制限モードで開いているとき**  
次のどれかが見えていれば制限モードです.
- 画面の上に「制限モードは安全にコードを閲覧するためのものです…」（Restricted Mode is intended for safe code browsing…）という帯が出ている
- 画面左下（ステータスバーの左端）に「**制限モード**」（Restricted Mode）と出ている

1. 帯の「**管理**」（Manage）, または左下の「**制限モード**」を押します.
2. 「ワークスペースの信頼」（Workspace Trust）のタブが開きます.
3. 「**信頼する**」（Trust）のボタンを押します.  
   （帯もボタンも見つからないとき: `Ctrl+Shift+P`（Mac は `Cmd+Shift+P`）→「ワークスペースの信頼を管理」（Workspaces: Manage Workspace Trust）と入力して選ぶと, 同じタブが開きます）
  
解除できると, 帯と左下の「制限モード」の表示が消えます.  

  **PlatformIO の準備を待つ**  
1. 画面左端に**アリの顔のアイコン**（PlatformIO）が出るまで待ちます. 初回は PlatformIO の準備で数分かかることがあります（右下に進み具合が出ます）.
2. アリのアイコンを押し, 「PROJECT TASKS」に `esp32dev` が出るまで待ちます.

</ul>
</details>
</ul>
  
制限モードが解除された状態であれば,「Open Config Editor」に進みます.  
<br><br>
  
## 5. Meridian Config Editor を開いて ESP32 に書き込む
まずは **ESP32-DevKitC だけ**（ボードに挿さない状態）で, ESP32とPCの通信動作を確かめます.

1. ESP32-DevKitC を USB ケーブルで PC につなぎます.  
2. meridian_config_editor.htmlをChromeで開きます. ビルドを手伝うプログラム（helper）も一緒に起動します.  
   <br>
   <img width="60%" alt="Meridian Config Editor" src="./docs/images/GettingStarted_140_1.png">
   <br><br>
3. 画面上の「**Load Config**」を押し, `Meridian_LITE_for_ESP32` → `src` → `config.h` を選びます.  
   ブラウザにファイルの読み書きの許可を求められたら, 許可します.  
   `keys.h` も一緒に読み込まれます（`keys.h` がないときは「New keys.h」を押して作ります）.  
4. 画面上の「**Preset:**」で **`ESP32_TEST`** を選びます.  
5. 「**keys.h Settings**」に WiFi の設定を入れます.
   - `WIFI_AP_SSID`: 2.4GHz のアクセスポイントの名前（SSID）
   - `WIFI_AP_PASS`: アクセスポイントのパスワード
   - `WIFI_SEND_IP`: この PC の IP アドレス. 「**My IP**」ボタンを押すと, 調べるためのコマンドが出ます.  
   Windows: `ipconfig | findstr IPv4`, Mac: `ipconfig getifaddr en0`, Ubuntu: `hostname -I` をターミナルで実行し, 出力結果の `192.168.…` を入れます.
6. 画面上部・右上の「**Save Config**」を押します. `config.h` が上書きされます. 「keys.h も保存しますか？」と出たら「**Save keys.h**」を押します.
7. 画面下部の**Flash & Monitor**の左のプルダウンメニューが ESP32 の種類に合っていることを確かめます.  
（ESP32-WROOM-32 は `ESP32_DevKitC(WROOM-32E)`, ESP32-WROVER-E は `ESP32_DevKitC(WROVER-E)`）.
8. 「**Build & Write**」を押します.  
ビルドが終わるとポートを選ぶ画面が出るので, ESP32 のポートを選んで「接続」を押します.  
   （ポートの名前の例: Windows は `COM3` など, Mac は `cu.usbserial-…` / `cu.SLAB_USBtoUART`, Ubuntu は `ttyUSB0`）  
   初回のビルドは数分かかります. 書き込みが終わるまで待ちます.
9. 「**ESP32 IP (Serial)**」の「**Read**」を押します. ESP32 が再起動し, 起動時の表示から ESP32 の IP アドレス（例: `192.168.1.12`）を読み取って表示します.

<ul>
<details>
<summary>書き込みがうまくいかないとき</summary>

- 「Build & Write」をもう一度押してみてください.
- 古い ESP32-DevKitC では, 書き込みが始まるときに ESP32 の **BOOT** ボタン（IO0）を押したままにすると書き込めることがあります.
- ポートが出ないときは, USB ケーブル（データ通信できるもの）と, USB シリアルのドライバ（CP210x / CH340）を確認してください.
- Ubuntu では, dialout グループに入ったあとログインし直したか確認してください.

</details>
</ul>
<br>
  
## 6. ブラウザ版コンソールで通信を確かめる
1. Config Editor の画面上の「**Open Console**」を押します.  
    別のタブで `meridian_console_lite.html` が開き, 「**Board IP**」に 5-9 で読んだ IP が入っています.  
   （入っていないときは, 5-9 の IP を入力します. `Network:` は `WIFI(DHCP)` のまま）
     
   <img width="800" alt="Meridian Config Editor" src="./docs/images/GettingStarted_140_2.png">
   <br><br>
2. 「**Connect**」を押します.
3. 右の状態の表示が「**Receiving**」になり, Message の `FRAME PC: … BOARD: …` の数字が増え続け, **`100Hz` 前後**になれば通信できています.
4. `ESP32_TEST` では, **ESP32 が L 系統 0 番（L0）にサインカーブの値を返すので, Axis Monitor の L0 のスライダーが左右に動きます**.  
スライダーの揺動が確認できれば, マイコンからの通信が届いていることを示します.  


<ul>
<details>
<summary>通信ができないとき</summary>

- 「Connect」で helper が起動しないと出たら, VS Code で `Open Console`（`esp32dev` → `Custom`）を一度実行してください.
- `keys.h` の `WIFI_SEND_IP` がこの PC の IP と合っているか確認してください（PC の IP は変わることがあります）. 直したら Save Config → Build & Write をやり直します.
- PC と ESP32 が同じアクセスポイント（同じネットワーク）につながっているか確認してください. ESP32 は 2.4GHz にしかつながりません.
- ファイアウォールで受信が止められていることがあります. セットアップ用スクリプトのファイアウォールの作業を実行してください.
- ESP32 の **EN** ボタンを押して再起動してみてください.

</details>
</ul>
<br>
  
## 7. Quick Startの成功　　
おつかれさまでした！
これで, 最初の動作確認は完了です.  
  
**Meridianの世界へようこそ！**  
  
MeridianとPCが無線で繋がり, ロボットを制御するための基本準備が整いました.  
  
<br>
<br>

---

# コマンドサーボを1つ接続してみる

コマンドサーボを1つESP32に接続し, PCからのサーボ操作を試します.  
<br>
  
## 準備物

- Quick Startで使用したもの  
- USBハブ(PCのUSBポートを電気的に保護するため)  
- TTLコマンド式サーボ1個(近藤科学 KRSシリーズ, FUTABA RS303/304, Feetech STS3215,SCS3023など)
- Meridian Board LITE (なくても可)
  
   <img width="300" alt="Meridian Config Editor" src="./docs/images/GettingStarted_140_3.png"><br>
   Meridian Board - LITE - v1.4.4.  ESP32 DevKitCを搭載して使用.  
<br>

## 設定

1. ESP32-DevKitCとサーボを接続します.  

   <details>
   <summary>Meridian Board LITEがある場合</summary>

   - ESP32-DevKitC を Meridian Boardに接続し, BoardのL系ラインにサーボを接続します.  
   <img width="300" alt="Meridian Config Editor" src="./docs/images/GettingStarted_140_5.png">

   </details>

   <details>
   <summary>Meridian Board LITEがない場合</summary>
   <ul>

   ESP32ピンとサーボの線を直接続します.  

   | ESP32 DevKitC | コマンドサーボ |
   | --- | --- |
   | 27番ピン | 信号線 |
   | 5V | VCC |
   | GND | GND |

   </ul>
   </details>
  
2. ESP32-DevKitC を **USBハブ経由** で PC につなぎます.  
3. meridian_config_editor.htmlをChromeで開きます.  
4. 画面上の「**Load Config**」を押し, `Meridian_LITE_for_ESP32` → `src` → `config.h` を選びます.  
   ブラウザにファイルの読み書きの許可を求められたら, 許可します.  
   `keys.h` も一緒に読み込まれます（`keys.h` がないときは「New keys.h」を押して作ります）.  
5. 画面上の「**Preset:**」で **`BOARD_TEST(One Servo)`** を選びます.  
6. **Operation Mode** の「**MRD_BOARD_SERVO_IF**」でボードタイプを選びます. ボードなしの場合はそのままにします.    
7. 「**keys.h Settings**」に WiFi の設定を入れます.(Quick Startと同じでよい)  
8. 中段の「**L-Line**」「**MOUNT_SERVO_TYPE_L**」でコマンドサーボのタイプを設定します.  
9. 次の「**Servo Arrays(MT/ID/CW/TRIM)**」の<b>Index[00]</b>の「**MOUNT(MT)**」でコマンドサーボのタイプを選択します.  
10. 画面上部・右上の「**Save Config**」を押して内容をセーブします.  
11. 画面下部の**Flash & Monitor**の左のプルダウンメニューが ESP32 の種類に合っていることを確かめます.  
（ESP32-WROOM-32 は `ESP32_DevKitC(WROOM-32E)`, ESP32-WROVER-E は `ESP32_DevKitC(WROVER-E)`）.
12. 「**Build & Write**」を押し, 書き込みが正常に完了するのを待ちます.  
13. 画面上部・右上の「**Open Console**」を押して**Meridian Console Lite**を開きます.  
14. Meridian Console Lite上部の「**Connect**」を押し, 接続の確立を確認します.  
15. Meridian Console Lite中段の「**Command**」のPowerとEnableにチェックを入れます.  
16. Axis MonitorのL0のスライダーを動かすと, サーボが動作します.  
17. Powerをアンチェックし, 画面上部の「**Disconnect**」を押して通信を完了します.  
  
<br><br>

---
  
# KHR-3HVへの搭載  
  
Meridian Board LITEをKHR-3HVに搭載し, PCからのサーボ操作を試します.  
<br>
  
## 準備物  
- Meridian Board LITE
- KHR-3HV(ロボット本体)
- USBハブ(PCのUSBポートを電気的に保護するため)  
  <br>
  <img width="200" alt="Meridian Config Editor" src="https://kondo-robot.com/kpc/wp-content/uploads/KHR-3-V3_1-01.jpg"><br>
  近藤科学 KHR-3HV  


<br>


## 初回の設定と起動　　

1. Meridian Board LITEをKHR-3HVに搭載し, サーボをボードに接続します.  

   <details>
   <summary>搭載例, ピンアサイン図</summary>
   <ul>

   <br>
   <img width="300" alt="Meridian Config Editor" src="./docs/images/Meridian_LITE_Mount_KHR3.png">
   <br>
   Meridian Board LITEはKHR-3HVのランドセルに格納できます.  
   <br>
   <br>
   <img width="100%" alt="Meridian Config Editor" src="./docs/images/GettingStarted_140_6.png">
   上図を参考に, ピンを接続してください.<br>
   サーボコネクタは, 信号線(コネクタの羽側)が基板の内側を向くよう接続します.<br>
   接続はサーボと電源のみでOKですが, ロボット本体の電源スイッチはOFFのままにします.    
   <br>
   </ul>
   </details>
  
2. ESP32-DevKitC を **USBハブ経由** で PC につなぎます.  
3. meridian_config_editor.htmlをChromeで開きます.  
4. 画面上の「**Load Config**」を押し, `Meridian_LITE_for_ESP32` → `src` → `config.h` を選びます.  
   ブラウザにファイルの読み書きの許可を求められたら, 許可します.  
   `keys.h` も一緒に読み込まれます（`keys.h` がないときは「New keys.h」を押して作ります）.  
5. 画面上の「**Preset:**」で **`KHR_3HV`** を選びます.  
6. **Operation Mode** の「**MRD_BOARD_SERVO_IF**」でボードタイプを選びます.  
7. 「**keys.h Settings**」に WiFi の設定を入れます.(Quick Startと同じでよい)  
8. 中段の「**L-Line**」「**R-Line**」で<b>43:KOICS3()</b>が選択されていることを確認します.  
9. 次の「**Servo Arrays(MT/ID/CW/TRIM)**」の<b>Index[00]</b>の「**MOUNT(MT)**」でコマンドサーボのタイプを選択します.  
10. 画面上部・右上の「**Save Config**」を押して内容をセーブします.  
11. 画面下部の**Flash & Monitor**の左のプルダウンメニューが ESP32 の種類に合っていることを確かめます.  
（ESP32-WROOM-32 は `ESP32_DevKitC(WROOM-32E)`, ESP32-WROVER-E は `ESP32_DevKitC(WROVER-E)`）.
12. 「**Build & Write**」を押し, 書き込みが正常に完了するのを待ちます.  
13. 画面上部・右上の「**Open Console**」を押して**Meridian Console Lite**を開きます.  
14. Meridian Console Lite上部の「**Connect**」を押し, 接続の確立を確認します.  
15. ここでサーボは脱力状態です.  ロボットのサーボを動かすことで, Axis Monitorのスライダーが動くことを確認します.  
16. ESP32-DevKitCとPCを接続しているUSBケーブルを抜きます.  
17. ロボット本体の電源をオンにします. ボードを通じてサーボとESP32に電力が供給されます.
18. ここでサーボは脱力状態です.  再度, ロボットのサーボを動かし, Axis Monitorのスライダーが動くことを確認します.  
    Meridian Console Lite上部の表示が「**Disconnect**」の場合は, 「**Connect**」を押し, 再接続します.  
19. Meridian Console Lite中段の「**Command**」のPowerとEnableにチェックを入れます.  
20. Meridian Console Lite中段の「**Command**」のDemoにチェックを入れます.  
    ロボットがサインカーブを描くような動きをすれば成功です.  
    サーボの角度や向きなどは未調整なのでバラバラでかまいません.  
21. Powerをアンチェックし, 画面上部の「**Disconnect**」を押して通信を完了します.  
<br>
<br>

---

# サーボ設定の調整 と サインカーブダンス
サーボの回転方向や初期位置をconfigやconsoleで設定できます.  
<br>

### 座標系  
Meridianでは, ヒューマノイドの回転軸の方向は,  基本的にROSと同じ座標系とします.  
ただし中心および左半身にこれを適用し,  右半身のZ軸(ヨー軸), X軸(ロール軸)については左半身のミラーとします.  
   <img width="600" alt="Meridian Config Editor" src="./docs/images/rotation_guide.png">

サーボ自体の設定がこのような設定になっていれば, Meridian側の設定ではサーボ方向の反転なし, トリムのみでOKです.  
<br>

### Meridian Config Editorでの設定　(EEPROM有効化)

1. EEPROM SettingsのEEPROM_SETを**オフ**, EEPROM_LOADを**オン**にし, **Save Config**の後で**Build&Write**でボードに書き込みます. <br> 
   こうすることで, この後Meridian ConsoleからEEPROMに設定した内容をボードの再起動後も有効にすることができます.  

   <details>
   <summary>設定値のプログラム書き込みとEEPROMの関係について</summary>
   <ul>

   <br>
   <img width="800" alt="Meridian Config Editor" src="./docs/images/GettingStarted_140_8.png">  

   サーボの設定は最終的に<b>ESP32のRAMに展開されたものが適用</b>されます.<br>
   <br>
   RAMに展開されるデータは,<br>
   ① PCからコードとしてUSB経由でマイコンに書き込まれたもの<br>
   ② マイコンのEEPROMに書き込まれたもの<br>
   のどちらかが適用されます.<br>
   <br>
   Config EditorのEEPROM Settingsの<br>
   <b>EEPROM_SET</b> がオン : ボードの起動時にコードの設定値がEEPROMに書き込まれます.<br>
   <b>EEPROM_LOAD</b> がオン : ボードの起動時にEEPROMの値がマイコンのRAMに展開されます. <br>
   <br>
   ゆえに, 初回のみEEPROM_SETをオンにし,  <br>
   <b>2回目以降はEEPROM_SET(オフ), EEPROM_LOAD(オン) として運用</b>することで, 以下の工程で行うEEPROMへの設定変更を再起動後も有効にすることができます.  <br>
   <br>
   サーボ設定はMeridian ConsoleのTrimモードから行い, EEPROMに書き込むことができます.  <br>
   <br>
   <img width="800" alt="Meridian Config Editor" src="./docs/images/GettingStarted_140_7.png">
   Meridian Config Editorの **Servo Arrays(MT/ID/CW/TRIM)** で行った設定は, マイコンのプログラム部分に書き込まれます. <br> 
   ここでは, CWについてはすべて1(CW), Trimはすべて0でもかまいません. (あとでEEPROM書き込み設定ができるため)<br>
   <br>

   </ul>
   </details>
<br>
  
### Meridian Console LITEでの設定　(トリムやCWの設定)

1. Connect状態にし,**Axis Monitor**の欄の下にある**Trim**ボタンを押します.  
2. Trimモード画面上部の **Enter Trim Mode** ボタンを押します.  
3. 画面右上のTorqueがONになっていることを確認します. ロボットのサーボはオンになっています.  
(注意 : サーボの角度がハードウェアの限界を超えてロックした状態だった場合, すぐにトルクをオフにしてください)  
4. 左下の **Rotation Reference**を押し, 回転方向の参考図を表示します.  
5. まずは回転方向を揃えます. 各スライダーを順番に右側(+側)に動かし, サーボの回転方向を調べます. 意図と逆だった箇所は**Rev**にチェックを入れます.  
6. 回転方向が整ったら, **Save to EEPROM** ボタンを押して, EEPROMに書き込みます.  
7. Exitボタンで抜けます.
8. ロボットを再起動します. ESP32ではEEPROM設定がRAMに展開されます.  
9. 再度,ConsoleをConnect状態にし, Trimモードに入ります.  
10. Enter Trim Modeを押します. 今度はトリム（サーボの初期位置）を設定します.  
11. サーボを操作し, トリムポジション(直立のI字ポーズ)になるように設定します.  
スライダー, -+ボタン, インプットフィールド+ENTER を使ってトリム値を決定します.  
12. 整ったら, Save to EEPROMを押し, 設定をEEPROMに書き込みます.  
13. Exitボタンを押します.  
14. ロボットを再起動し, 起動後に直立ポーズになることを確認します.  
15. Console から, **Command** のPower, Enable, Demoの3箇所にチェックを入れることで, サインカーブダンスを行います.  
    <br>
    [![dance](https://img.youtube.com/vi/Wfc9j4Pmr3E/0.jpg)](https://www.youtube.com/watch?v=Wfc9j4Pmr3E)  

サインカーブダンスは100HzでPCから動作をストリーミングしています.  
  
ぬるぬる動く喜びのダンスを確認できたら**おめでとうございます**.  
ここがデスクトップ・フィジカルAI開発の入り口になるかもしれません!  
   <br>
   <br>

---

# IMUセンサー, SDカード, リモコンの搭載　　
  
### IMUセンサー

   9軸(6軸)センサーとして, BNO055やMPU6050を接続できます.  
   ボード右上のI2Cポートに, 3.3V駆動の9軸(6軸)センサーを接続します.  

### SDカード

   SDカードは右側のSDポートに接続可能です.  
   ピンアサインは秋月電子の**AE-MICRO-SD-DIP**のコネクタ配列と同じです.  

### リモコン

   リモコンは近藤サーボの場合は**KRR-5FH**をサーボラインのR系に接続します.  

### ボードのピンアサイン

   <img width="80%" alt="Meridian Config Editor" src="./docs/images/GettingStarted_140_6.png">
   <br>
   <br>

### Configの設定 

   Config Editorの**Hardware Mount**の項目で, 接続したハードウェアに応じてトグルやプルダウンを設定します.  
   <img width="691" alt="Meridian Config Editor" src="./docs/images/GettingStarted_140_9.png">

### 基板の種類と通信の設定

Config Editorまたは`config.h`で, 必要に応じて設定します.  

<ul>
<details>
<summary>設定項目の説明</summary>
<ul>


- `MRD_BOARD_SERVO_IF`: お使いの基板の回路に合わせます. `1`はSN74LXC1T45版（R系統 TX=14 / RX=13）, `0`は旧3ステートバッファ版（R系統 TX=17 / RX=16）です.
- `PIN_RESET_LAN`: 有線LAN（W5500）のリセットピンです. 初期値は配線なし（`-1`）です. 配線した場合は, 空いているGPIOを設定します（14はSN74LXC1T45版のR系統 TXと重なります）.
- `UDP_FAILSAFE_MS`: PCから正しいデータが届かない状態がこの時間（ミリ秒）続くと, 全サーボを脱力させます. データが再び届くと元に戻ります. `0`で無効です.
- `MONITOR_FRAME_DELAY`: `1`にすると, 処理が`FRAME_DURATION`の時間内に終わらなかったときに, その遅れをシリアルモニタに表示します.
- WiFi接続では, `WIFI_SEND_IP`に設定したPCから届いたデータだけを受け付けます.

</ul>
</details>
</ul>

<br>
<br>  

---

# Meridian_console.py  
  
[Meridian_console.py](https://github.com/Ninagawa123/Meridian_console)は pythonバージョンのPC用Meridian通信コンソールです.  
ROS1,ROS2の入出力やValkeyの送受信, 独自フォーマットの制御プログラムであるLogicCartridgeの使用などができます.  
モーション作成ソフトの[LegacyMotionEditor](https://github.com/Ninagawa123/LegacyMotionEditor)とも連携します.  
<br>
<br>  

---

# 詳細情報  

<ul>
<details>
<summary>コーディングルール</summary>
<ul>  
コードの命名規則はLLVM準拠とし, 内容を "Meridian_LITE_for_ESP32/.clang-format" ファイルにコメントしています.  
</ul>
</details>
</ul>



<ul>
<details>
<summary>ファイル構造</summary>
<ul>

```text
Meridian_LITE_for_ESP32
│
├── lib
│   ├── ESP32Wiimote              // Wiiリモコンのライブラリ
│   ├── IcsClass_V210             // KONDO ICSサーボのライブラリ
│   └── gs2d                      // サーボライブラリ（今後対応予定. 現在は未使用）
│
├── src
│   ├── config.h                  // Meridianの主なconfig設定
│   ├── keys.h                    // WiFiのSSIDやパスワードなど（ひな形から自動で作られ, Gitには入らない）
│   ├── keys.h.example            // keys.hのひな形
│   ├── main.cpp                  // メインプログラム
│   ├── main.h                    // メインプログラムのヘッダファイル
│   │
│   ├── mrd_bt_pad.h              // リモコンパッド関連
│   ├── mrd_command.h             // マスターコマンド
│   ├── mrd_disp.h                // メッセージ関連
│   ├── mrd_eeprom.h              // EEPROM関連
│   ├── mrd_ether.h               // 有線LAN（W5500）関連
│   ├── mrd_gyro.h                // ジャイロフィードバック
│   ├── mrd_move.h                // モーション設定
│   ├── mrd_sd.h                  // SDメモリ関連
│   ├── mrd_servo.h               // サーボ処理（各プロトコル層の振り分け）
│   ├── mrd_util.h                // 細かい関数
│   ├── mrd_wifi.h                // WiFi関連
│   ├── mrd_wire0.h               // I2C関連
│   │
│   └── mrd_module                // モジュールディレクトリ
│       ├── mv_firstIK.h          // 簡易IK関連（スタブ）
│       ├── mv_motionplay.h       // モーション再生（スタブ）
│       ├── sv_base.h             // サーボ通信の土台（半二重UART・送受信・ステッパー・共通部品）
│       ├── sv_dxl1.h             // DYNAMIXEL Protocol 1.0
│       ├── sv_dxl2.h             // DYNAMIXEL Protocol 2.0
│       ├── sv_ftbrx.h            // 双葉 RS30x
│       ├── sv_ftc.h              // Feetech STS/SCS
│       ├── sv_hitec.h            // Hitec HSR
│       ├── sv_ics.h              // KONDO ICS
│       ├── sv_pmx.h              // KONDO PMX
│       ├── sv_pwm.h              // PWMサーボ（本体ピン / PCA9685）
│       └── sv_xbus.h             // JR PROPO XBUS
│
├── tools
│   ├── editor_helper.py          // Config Editor / Console のヘルパー（ビルド, UDPの中継など）
│   ├── mrd_keys.py               // keys.hの作成とチェック
│   └── pio_config_tools.py       // PlatformIOのタスクとビルド前のチェック
│
├── .vscode                       // VS Codeの設定
├── .clang-format                 // コードフォーマットの設定
├── .clangd                       // clangd（コード補完）の設定
├── .gitignore                    // Gitに入れないファイルの設定
├── Meridian_LITE_for_ESP32.code-workspace // VS Codeのワークスペース
└── platformio.ini                // PlatformIOの設定（ボードの種類, ライブラリなど）
```

</ul>
</details>
</ul>

<ul>
<details>
<summary>フローチャート</summary>
<ul><br>
<img width="600" alt="Meridian_Lite_flowchart" src="./docs/images/Meridian_Lite_flowchart_v1.4.0.png">
</ul>
</details>
</ul>


その他, 詳細な使い方については準備中です.  
お急ぎの方はコードをAIに読み込ませて質問することで, 使用方法や設定方法の回答が得られると思います.  
<br>
<br>  

---

# トラブルシューティング　
  
## BNO055でデータが取得できない!  
**原因: プルアップが必要です**  
BNO_055とのI2C通信がうまくいかない場合は, 写真のように10kΩ程度の抵抗でプルアップすることでI2Cの通信品質が改善する場合があります.  
<img width="300" alt="pullup" src="./docs/images/pullup.jpg">  
<br>

## R系統のサーボが反応しない!（ESP32-WROVER-E）
**原因: GPIO16と17はPSRAMが使用しています**  
ESP32-WROVER-Eでは, GPIO16と17をサーボ用に使うことができません.  
- SN74LXC1T45版の基板を使い, `config.h`の`MRD_BOARD_SERVO_IF`を`1`にします. ビルドの種類（env）は`esp32wrover`を選びます.
- 旧3ステートバッファ版の基板（`MRD_BOARD_SERVO_IF`が`0`）は, R系統にGPIO16と17を使うため, WROVER-Eでは使えません（ビルドがエラーで止まります）. ESP32-WROOM-32（env `esp32dev`）を使ってください.

<br>

---
# バージョン更新履歴  

### 2026.12.28 v1.4.0  
htmlでのConfig.h編集に対応.  
各メーカーのサーボに対応.  
その他, v1.2.0の要素を導入.    
<br>

---
# ライセンス

MIT License（[LICENSE](LICENSE)）. `Meridian_LITE_for_ESP32/lib/` の各ライブラリは, それぞれのライセンスに従います. 
<br>
<br>
<br>
<br>
