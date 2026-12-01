#ifndef __MERIDIAN_CONFIG__
#define __MERIDIAN_CONFIG__

//==================================================================================================
//  MERIDIAN - LITE - ESP32の配線
//==================================================================================================
//
// ESP32devkitC  -  デバイス
//   3V3         -  BNO005 VIN
//   21          -  BNO005 SCL
//   22          -  BNO005 SDA
//   GND         -  BNO005 GND
//
//   4  EN       -  ICS変換基板 R系統 EN
//   13 RX       -  ICS変換基板 R系統 TX(v1.4.0で変更)
//   14 TX       -  ICS変換基板 R系統 RX(v1.4.0で変更)
//   5V          -  ICS変換基板 IOREF
//   GND         -  ICS変換基板 GND
//
//   33 EN       -  ICS変換基板 L系統 EN
//   32 RX       -  ICS変換基板 L系統 TX
//   27 TX       -  ICS変換基板 L系統 RX
//   5V          -  ICS変換基板 IOREF
//   GND         -  ICS変換基板 GND
//
//   19          -  SPI_MISO
//   23          -  SPI_MOSI
//   18          -  SPI_CSK
//   15          -  SPI_CS SD(起動時LOW必須, 外部PU厳禁)
//   05          -  SPI_CS BOARD PIN(Etherなど)
//
//   00          -  NG/起動時HIGH必須
//   01          -  NG(USBシリアルTX0)
//   02          -  NG/起動時HIGH必須
//   03          -  NG(USBシリアルRX0)
//   06          -  NG(FLASH SCK)
//   07          -  NG(FLASH D0)
//   08          -  NG(FLASH D1)
//   09          -  NG(FLASH HD)
//   10          -  NG(FLASH WP)
//   11          -  NG(FLASH CS)
//   12          -  NG(起動時LOW必須/電圧設定1.8Vor3.3V)
//   16          -  NG(PSRAM)
//   17          -  NG(FLASH CS)
//   25          -  Available/BOARD PIN(Input/Output)/DAC出力0-3.3V
//   26          -  Available/BOARD PIN(Input/Output)/DAC出力0-3.3V
//   34          -  Available/BOARD PIN, アナログ入力のみ（PD/PD/出力不可）
//   35          -  Available/BOARD PIN, アナログ入力のみ（PD/PD/出力不可）
//   39          -  Available/アナログ入力のみ（PD/PD/出力不可）
//   36          -  Available/アナログ入力のみ（PD/PD/出力不可）

//==================================================================================================
//  サーボIDとロボット部位、軸との対応表 (KHR-3HVの例)
//==================================================================================================
//
// ID    Parts/Axis <ICS_Left_Upper SIO1,SIO2>
// [L00] 頭/ヨー
// [L01] 左肩/ピッチ
// [L02] 左肩/ロール
// [L03] 左肘/ヨー
// [L04] 左肘/ピッチ
// [L05] -
// ID    Parts/Axis <ICS_Left_Lower SIO3,SIO4>
// [L06] 左股/ロール
// [L07] 左股/ピッチ
// [L08] 左膝/ピッチ
// [L09] 左足首/ピッチ
// [L10] 左足首/ロール
// ID    Parts/Axis  <ICS_Right_Upper SIO5,SIO6>
// [R00] 腰/ヨー
// [R01] 右肩/ピッチ
// [R02] 右肩/ロール
// [R03] 右肘/ヨー
// [R04] 右肘/ピッチ
// [R05] -
// ID    Parts/Axis  <ICS_Right_Lower SIO7,SIO8>
// [R06] 右股/ロール
// [R07] 右股/ピッチ
// [R08] 右膝/ピッチ
// [R09] 右足首/ピッチ
// [R10] 右足首/ロール

//==================================================================================================
//  Meridim90配列 一覧表
//==================================================================================================
//
// [00]      マスターコマンド デフォルトは90 で配列数も同時に示す
// [01]      シーケンス番号
// [02]-[04] IMU/AHRS:acc_x,acc_y,acc_z      加速度x,y,z
// [05]-[07] IMU/AHRS:gyro_x,gyro_y,gyro_z   ジャイロx,y,z
// [08]-[10] IMU/AHRS:mag_x,mag_y,mag_z      磁気コンパスx,y,z
// [11]      IMU/AHRS:temp                   温度
// [12]-[14] IMU/AHRS:DMP ROLL,PITCH,YAW     DMP推定値 ロール,ピッチ,ヨー
// [15]      ボタンデータ1
// [16]      ボタンアナログ1(Stick Left)
// [17]      ボタンアナログ2(Stick Right)
// [18]      ボタンアナログ3(L2,R2 アナログ)
// [19]      モーション設定(フレーム数)
// [20]      サーボID LO  コマンド
// [21]      サーボID LO  データ値
// [...]     ...
// [48]      サーボID L14 コマンド
// [49]      サーボID L14 データ値
// [50]      サーボID RO  コマンド
// [51]      サーボID RO  データ値
// [...]     ...
// [78]      サーボID R14 コマンド
// [79]      サーボID R14 データ値
// [80]-[85] free
// [86]      INA226等 の電圧
// [87]      INA226等 の電流
// [MRDM_LEN-2] ERROR CODE
// [MRDM_LEN-1] チェックサム

//-------------------------------------------------------------------------
//  各種設定
//-------------------------------------------------------------------------

// Meridimの基本設定
#define MRDM_LEN        90  // Meridim配列の長さ設定(デフォルトは90)
#define FRAME_DURATION  10  // 1フレームあたりの単位時間(単位ms, デフォルトは10)
#define CHARGE_TIME     200 // 起動時のコンデンサチャージ待機時間(単位ms)
#define MRD_L_ORIGIDX   20  // Meridim配列のL系統の最初のインデックス(デフォルトは20)
#define MRD_R_ORIGIDX   50  // Meridim配列のR系統の最初のインデックス(デフォルトは50)
#define MRD_SERVO_SLOTS 15  // Meridim配列の1系統あたりの最大接続サーボ数(デフォルトは15)

// 各種ハードウェアのマウント有無
#define MOUNT_SD      1           // SDカードリーダーの有無s(0:なし, 1:あり)
#define MOUNT_IMUAHRS BNO055_AHRS // IMU/AHRSの搭載 NO_IMU, MPU6050_IMU, MPU9250_IMU, BNO055_AHRS, LSM6DSV16X_IMU
#define MOUNT_PAD     PC          // ジョイパッドの搭載 PC, KRR5FH, WIIMOTE (MERIMOTE, BLUERETRO はLITE未対応. PCからの値をそのまま使う)

// 動作モード
#define MODE_ESP32_STANDALONE 0 // ESP32をボードに挿さず動作確認(0:NO, 1:YES)
#define MRD_BOARD_SERVO_IF    1 // ボードのサーボUART回路(0:3ステートバッファ版 R系統TX17/RX16, 1:SN74LXC1T45版 R系統TX14/RX13)
                                // 1は受信中にTXの出力を切る. 送信エコーの有無はどちらも起動時に自動判定(ECHO_AUTO)
                                // ※0はGPIO16/17を使うため, PSRAM付きのWROVER(env esp32wrover)では使えない
#define MODE_UDP_RECEIVE      1 // PCからのデータ受信(0:OFF, 1:ON, 通常は1)
#define MODE_UDP_SEND         1 // PCへのデータ送信(0:OFF, 1:ON, 通常は1)

// Wifi/有線LANの設定(SSID, パスワード, 固定IP, MACアドレス等は別途keys.hで指定)
#define MODE_ETHER    0 // WiFiか有線LANか(0:wifi, 1:有線LAN, 通常は0)
#define MODE_FIXED_IP 0 // WiFi用IPアドレスを固定するか(0:NO, 1:YES)
#define UDP_TIMEOUT   4 // UDPの待受タイムアウト(単位ms,推奨値0)
#define UDP_FAILSAFE_MS 0 // PCから正しいフレームがこの時間(ms)届かなければ全サーボのコマンドを0(脱力)にする(0:無効)

// EEPROMの設定
#define EEPROM_SIZE    2880 // 使用するEEPROMのサイズ(バイト). 1ページ=Meridim90の90語=180バイト. 2880で16ページ(P0-P15)
                            // 10200+p(読み出し)/10300+p(書き込み)はこのサイズに収まるページだけ. 540以上(P0-P2)が必須
#define EEPROM_SET     1    // 起動時にEEPROMにconfig.hの内容をセット(mrd_eeprom_write)
                            // ※1なら起動のたびにP0-P2をconfig.hの値で書き直す(コンソールで保存したP1のトリム等も上書きされる)
                            //   EEPROMに保存した値を起動後も使うには EEPROM_SET 0, EEPROM_LOAD 1 にする
#define EEPROM_PROTECT 0    // EEPROMの書き込み保護(0:保護しない, 1:書き込み禁止)
#define EEPROM_LOAD    1    // 起動時にEEPROMのP1(サーボ設定)を諸設定にロードする(0:しない, 0以外:する)
#define EEPROM_DUMP    0   // 起動時のEEPROMデータのダンプ表示
#define EEPROM_STYLE   Dec // 起動時のEEPROM内容のダンプ表示の書式(Bin,Hex,Dec)

// 動作チェックモード
#define CHECK_SD_RW     1 // 起動時のSDカードリーダーの読み書きチェック
#define CHECK_EEPROM_RW 0 // 起動時に, EEPROMの各ページに印とチェックサムがあるか(書いたページか)を表示

// シリアルモニタリング
#define MONITOR_FRAME_DELAY       1    // シリアルモニタでフレーム遅延時間を表示(0:OFF, 1:ON)
#define MONITOR_UDP_TIMEOUT       1    // シリアルモニタでUDPの受信タイムアウトを表示(0:OFF, 1:ON. 多くても5秒に1回)
#define MONITOR_FLOW              0    // シリアルモニタでフローを表示(0:OFF, 1:ON)
#define MONITOR_ERR_SERVO         0    // シリアルモニタでサーボエラーを表示(0:OFF, 1:ON)
#define MONITOR_ERR_ALL           0    // 全経路の受信エラー率を表示
#define MONITOR_SEQ               0    // シリアルモニタでシーケンス番号チェックを表示(0:OFF, 1:ON)
#define MONITOR_PAD               0    // シリアルモニタでリモコンのデータを表示(0:OFF, 1:ON)
#define MONITOR_SUPPRESS_DURATION 8000 // 起動直後のタイムアウトメッセージ抑制時間(単位ms)

// I2C設定, I2Cセンサ関連設定
#define I2C0_SPEED       400000 // I2Cの速度(400kHz推奨)
#define IMUAHRS_INTERVAL 10     // IMU/AHRSのセンサの読み取り間隔(ms)
#define MOUNT_INA226      0     // INA226(電流・電圧センサ. I2C0)の搭載(0:なし, 1:あり). 電圧をMeridim[86](V×100), 電流を[87](mA)に入れる
#define INA226_ADDR       0x40  // INA226のI2Cアドレス(A0/A1で0x40-0x4F)
#define INA226_SHUNT_MOHM 100.0 // INA226のシャント抵抗(mΩ). 電流の範囲は ±81.92mV / シャント抵抗
#define INA226_INTERVAL   10    // INA226の読み取り間隔(ms). IMUと同じタスクで読むので, IMUAHRS_INTERVAL より短くはならない

// SPI設定
#define SPI0_SPEED 30000000 // SPI通信の速度(Hz)

// PC接続関連設定
#define SERIAL_PC_BPS     921600 // PCとのシリアル速度(モニタリング表示用)
#define SERIAL_PC_TIMEOUT 2000   // PCとのシリアル接続確立タイムアウト(ms)

// JOYPAD関連設定
#define PAD_INIT_TIMEOUT 10000 // 起動時のJOYPADの接続確立のタイムアウト(ms)
#define PAD_INTERVAL     10    // JOYPADのデータを読みに行くフレーム間隔 (※KRC-5FHでは4推奨. WIIMOTEは毎フレーム読む)
#define PAD_BUTTON_MERGE 1     // 0:JOYPADのボタンデータでMeridim受信値を上書き, 1:Meridim受信値に論理和
#define PAD_GENERALIZE   1     // ジョイパッドの入力値をPS系に一般化する

// ピンアサイン
#define PWM_PIN_MODE       0  // ピン25/26の用途(0:LED(従来), 1:本体PWMサーボ2ch, 2:PCA9685用I2C(Wire1, SDA=25, SCL=26))
                              // ※1/2の場合, エラーLED(25)とBT LED(26)は使えない
#define PIN_ERR_LED        25 // LED用 処理が時間内に収まっていない場合に点灯
#define PIN_EN_L           33 // サーボL系統のENピン
#define PIN_TX_L           27 // サーボL系統のTXピン(Serial1)
#define PIN_RX_L           32 // サーボL系統のRXピン(Serial1)
#define PIN_EN_R           4  // サーボR系統のENピン
#define PIN_TX_R           (MRD_BOARD_SERVO_IF == 1 ? 14 : 17) // サーボR系統のTXピン(Serial2. MRD_BOARD_SERVO_IFで決まる)
#define PIN_RX_R           (MRD_BOARD_SERVO_IF == 1 ? 13 : 16) // サーボR系統のRXピン(Serial2. MRD_BOARD_SERVO_IFで決まる)
#define PIN_CHIPSELECT_SD  15 // SDカード用のCSピン
#define PIN_CHIPSELECT_LAN 5  // 有線LAN用のCSピン
#define PIN_RESET_LAN      -1 // W5500リセットピン. 配線なし(-1). W5500のリセットを配線した場合は空きGPIOを設定する
                              // (14はSN74LXC1T45版のPIN_TX_Rと重なるため使わない. 現在のコードは未使用)
#define PIN_I2C0_SDA       22 // I2CのSDAピン
#define PIN_I2C0_SCL       21 // I2CのSCLピン
#define PIN_LED_BT         26 // Bluetooth接続確認用ピン(点滅はペアリング,点灯でリンク確立)
#define PIN_PWM_0          25 // 本体PWMサーボ0 (PWM_PIN_MODE 1)
#define PIN_PWM_1          26 // 本体PWMサーボ1 (PWM_PIN_MODE 1)
#define PIN_I2C1_SDA       25 // I2C1(Wire1)のSDA (PCA9685 の PWM_PIN_MODE 2)
#define PIN_I2C1_SCL       26 // I2C1(Wire1)のSCL (PCA9685 の PWM_PIN_MODE 2)

#if defined(MRD_ESP32_WROVER) && MRD_BOARD_SERVO_IF == 0
#error "MRD_BOARD_SERVO_IF 0 uses GPIO16/17 for the R line, but they belong to the PSRAM of the WROVER (env esp32wrover). Use MRD_BOARD_SERVO_IF 1 or env esp32dev."
#endif

//-------------------------------------------------------------------------
// サーボ設定
//-------------------------------------------------------------------------

// コマンドサーボの種類
// 00: NOSERVO (マウントなし),            01: PWM_S (本体ピンPWM)
// 11: PCA9685 (I2C_PCA9685toPWM),      21: FTBRSX (FUTABA_RSxTTL, RS30x)
// 31: DXL1 (DYNAMIXEL 1.0, AX/RX/MX), 32: DXL2 (DYNAMIXEL 2.0, Xシリーズ)
// 43: KOICS3 (KONDO_ICS 3.5 / 3.6),    44: KOPMX (KONDO_PMX, RS-485変換経由)
// 51: JRXBUS (JRPROPO_XBUS),          71: HTCHSR (Hitec_HSR)
// 61: FTCSTS (FEETECH_STS),            62: FTCSCS (FEETECH_SCS) ※STSとSCSは別物. 同じ系統に両方あれば位置を交互に読む
#define MOUNT_SERVO_TYPE_L 43 // L系統のコマンドサーボの種類
#define MOUNT_SERVO_TYPE_R 43 // R系統のコマンドサーボの種類

// サーボ関連設定
#define SERVO_BAUDRATE_L    1250000 // L系統のサーボの通信速度bps(ICS:1250000, FEETECH:1000000, DXL:サーボの設定値(AXは1M, MX/RXは57600), FUTABA:460800推奨, XBUS:250000, HITEC:19200, PMX:3000000推奨)
#define SERVO_BAUDRATE_R    1250000 // R系統のサーボの通信速度bps(ICS:1250000, FEETECH:1000000, DXL:サーボの設定値(AXは1M, MX/RXは57600), FUTABA:460800推奨, XBUS:250000, HITEC:19200, PMX:3000000推奨)
#define SERVO_TIMEOUT_L     2       // L系統のサーボ返信待ちのタイムアウト時間(ms)
#define SERVO_TIMEOUT_R     2       // R系統のサーボ返信待ちのタイムアウト時間(ms)
#define SERVO_LOST_ERR_WAIT 6       // 連続何フレームサーボ信号をロストしたら異常とするか
#define SERVO_STEP_MAX      15.0     // 1フレームあたりの指令値の最大変化量(degree)
#define SERVO_UNMOUNT_REPLY 0       // マウントしていないサーボのスロットへの返信値(0:0を返す, 1:受信した値をそのまま返す)

// FEETECH(STS/SCS)サーボ関連設定. 系列(STS/SCS)はスロットの種類(61/62)で決まる. 起動時にサーボの値と違えば警告を表示する
#define SERVO_FTC_STS_RANGE        360.0 // STSの位置値0-4095に対応する角度範囲(degree)
#define SERVO_FTC_SCS_RANGE        300.0 // SCSの位置値0-1023に対応する角度範囲(degree, SCS0009等. 機種により異なる)
#define SERVO_FTC_SCS_SPEED        1500  // SCSの目標速度(位置値/秒). SCSは0だと駆動しない. 1500で約440deg/s(300deg機種)
#define SERVO_FTC_FIX_RETURN_DELAY 1     // 起動時に応答遅延時間が0でなければ0に書き換える(0:しない, 1:する)
                                         // ※サーボのEEPROMに保存される. 0でないと1系統15台で100Hzを維持できない
#define SERVO_FTC_READ_PER_FRAME   15    // 1フレームに現在位置を読むサーボ数(超える分は次のフレームで順に読む. STS/SCS混在時はその系列の中で)
#define SERVO_FTC_SEND_PER_FRAME   15    // 1フレームに目標位置を送るサーボ数(超える分は次のフレームで順に送る. トルクONにするサーボは必ず送る)

// DYNAMIXEL Protocol 1.0/2.0 サーボ関連設定. 通信速度は事前にDYNAMIXEL Wizard等で1Mbps以上にしておく
#define SERVO_DXL_FIX_RETURN_DELAY 1 // 起動時に応答遅延時間(初期値500us)が0でなければ0に書き換える(0:しない, 1:する)
                                     // ※サーボのEEPROMに保存される. 書き換えの際は一度トルクOFFにする
#define SERVO_DXL1_READ_PER_FRAME  15 // DXL1: 1フレームに現在位置を読むサーボ数(超える分は次のフレームで順に読む)
#define SERVO_DXL1_SEND_PER_FRAME  15 // DXL1: 1フレームに目標位置を送るサーボ数(超える分は次のフレームで順に送る. トルクONにするサーボは必ず送る)
#define SERVO_DXL2_READ_PER_FRAME  15 // DXL2: 1フレームにSyncReadで現在位置を読むサーボ数(超える分は次のフレームで順に読む)
#define SERVO_DXL2_SEND_PER_FRAME  15 // DXL2: 1フレームに目標位置を送るサーボ数(超える分は次のフレームで順に送る. トルクONにするサーボは必ず送る)

// KONDO ICS / PMX サーボ関連設定. 位置の命令と現在位置の返信が1組のため, 送る台数と読む台数は同じ
#define SERVO_ICS_PER_FRAME 15 // ICS: 1フレームに送受信するサーボ数(超える分は次のフレームで順に. トルクON/OFFが変わるサーボは必ず)
#define SERVO_PMX_PER_FRAME 15 // PMX: 1フレームに送受信するサーボ数(超える分は次のフレームで順に. トルクON/OFFが変わるサーボは必ず)

// JR XBUSサーボ関連設定. 通信速度は250000bps固定. 50Hzで全サーボへ送信(戻り値なし, 指令値を返す)
#define SERVO_XBUS_ANGLE180 0 // サーボ側の180度モードに合わせる(0:通常 ±60deg=900-2100us, 1:180度モード ±90deg)

// Hitec HSRサーボ関連設定. 通信速度は19200bps固定. 1台ずつ処理する
//   動作中(トルクONのサーボあり): 位置を送るだけ(返信は待たず, 指令値を返す)
//   脱力中(全サーボOFF): 現在位置を読むだけ(角度値は送らず, 読み取った角度を返す)
#define SERVO_HTC_PER_FRAME  1    // 1フレームに位置を送る/読むサーボ数(1台約4.2ms). 送る場合は各サーボ50Hzまで
                                  // 1なら2台まで各50Hz, 4台で各25Hz
#define SERVO_HTC_US_PER_DEG 10.0 // 1degあたりのパルス幅(us). 1500us中心, 550-2450us
#define SERVO_HTC_SPEED      0xFF // 現在位置の読み出し(0xE9)で同時に設定される速度(1-255. 0xFFはEEPROMの初期値)

// PWMサーボ(本体ピン25/26, PCA9685)関連設定. 50Hz, 動作命令のみ(戻り値なし). ピンの用途は PWM_PIN_MODE で選ぶ
// パルス幅と角度の範囲はスロットごと(IXL_PWM_CENTER などの配列)
#define I2C1_SPEED     400000   // I2C1(Wire1. PCA9685)の速度
#define PCA9685_NUM    1        // PCA9685の枚数(0-2). 1枚目は偶数フレーム, 2枚目は奇数フレームで更新(各50Hz)
#define PCA9685_ADDR_0 0x40     // 1枚目のI2Cアドレス
#define PCA9685_ADDR_1 0x41     // 2枚目のI2Cアドレス(A0をHIGHに)
#define PCA9685_OSC_HZ 25000000 // 内蔵発振器の周波数. 個体差でパルス幅がずれる場合に実測値に合わせる

// FUTABA RS30xサーボ関連設定. 通信速度は最大460800bps(初期値115200bps)
#define SERVO_FTB_READ_PER_FRAME 8 // 1フレームに現在位置を読むサーボ数(超える分は次のフレームで順に読む)
                                   // 460800bpsで1台あたり約0.5ms. 15台を毎フレーム読むと100Hzに収まらない
#define SERVO_FTB_SEND_PER_FRAME 15 // 1フレームに目標位置を送るサーボ数(超える分は次のフレームで順に送る. トルクONにするサーボは必ず送る)

// 各サーボ系統の最大サーボマウント数
#define IXL_MAX 15 // L系統の最大サーボ数. 標準は15.
#define IXR_MAX 15 // R系統の最大サーボ数. 標準は15.

// L系統のサーボのマウントの設定
// 00: NOSERVO (マウントなし),            01: PWM_S (本体ピンPWM)
// 11: PCA9685 (I2C_PCA9685toPWM),      21: FTBRSX (FUTABA_RSxTTL, RS30x)
// 31: DXL1 (DYNAMIXEL 1.0, AX/RX/MX), 32: DXL2 (DYNAMIXEL 2.0, Xシリーズ)
// 43: KOICS3 (KONDO_ICS 3.5 / 3.6),    44: KOPMX (KONDO_PMX, RS-485変換経由)
// 51: JRXBUS (JRPROPO_XBUS),          71: HTCHSR (Hitec_HSR)
// 61: FTCSTS (FEETECH_STS),            62: FTCSCS (FEETECH_SCS) ※STSとSCSは別物. 同じ系統に両方あれば位置を交互に読む
// ※UARTのサーボは系統の種類(MOUNT_SERVO_TYPE_L/R)と同じもの(FEETECHは61/62)にする. 1/11はPWMの対応表で使う
int IXL_MT[IXL_MAX] = {
    43, // [00]Head Yaw
    43, // [01]Left Shoulder Pitch
    43, // [02]Left Shoulder Roll
    43, // [03]Left Elbow Yaw
    43, // [04]Left Elbow Pitch
    43, // [05]Left Hip Yaw
    43, // [06]Left Hip Roll
    43, // [07]Left Hip Pitch
    43, // [08]Left Knee Pitch
    43, // [09]Left Ankle Pitch
    43, // [10]Left Ankle Roll
    0, // [11]None
    0, // [12]None
    0, // [13]None
    0  // [14]None
};

// R系統のサーボのマウントの設定
// 00: NOSERVO (マウントなし),            01: PWM_S (本体ピンPWM)
// 11: PCA9685 (I2C_PCA9685toPWM),      21: FTBRSX (FUTABA_RSxTTL, RS30x)
// 31: DXL1 (DYNAMIXEL 1.0, AX/RX/MX), 32: DXL2 (DYNAMIXEL 2.0, Xシリーズ)
// 43: KOICS3 (KONDO_ICS 3.5 / 3.6),    44: KOPMX (KONDO_PMX, RS-485変換経由)
// 51: JRXBUS (JRPROPO_XBUS),          71: HTCHSR (Hitec_HSR)
// 61: FTCSTS (FEETECH_STS),            62: FTCSCS (FEETECH_SCS) ※STSとSCSは別物. 同じ系統に両方あれば位置を交互に読む
// ※UARTのサーボは系統の種類(MOUNT_SERVO_TYPE_L/R)と同じもの(FEETECHは61/62)にする. 1/11はPWMの対応表で使う
int IXR_MT[IXR_MAX] = {
    43, // [00]Waist Yaw
    43, // [01]Right Shoulder Pitch
    43, // [02]Right Shoulder Roll
    43, // [03]Right Elbow Yaw
    43, // [04]Right Elbow Pitch
    43, // [05]Right Hip Yaw
    43, // [06]Right Hip Roll
    43, // [07]Right Hip Pitch
    43, // [08]Right Knee Pitch
    43, // [09]Right Ankle Pitch
    43, // [10]Right Ankle Roll
    0, // [11]None
    0, // [12]None
    0, // [13]None
    0  // [14]None
};

// L系統のコード上のサーボIndexに対し, 実際に呼び出すハードウェアのID番号
int IXL_ID[IXL_MAX] = {
    0, // [00]Head Yaw
    1, // [01]Left Shoulder Pitch
    2, // [02]Left Shoulder Roll
    3, // [03]Left Elbow Yaw
    4, // [04]Left Elbow Pitch
    5, // [05]Left Hip Yaw
    6, // [06]Left Hip Roll
    7, // [07]Left Hip Pitch
    8, // [08]Left Knee Pitch
    9, // [09]Left Ankle Pitch
    10, // [10]Left Ankle Roll
    0, // [11]None
    0, // [12]None
    0, // [13]None
    0  // [14]None
};

// R系統のコード上のサーボIndexに対し, 実際に呼び出すハードウェアのID番号
int IXR_ID[IXR_MAX] = {
    0, // [00]Waist Yaw
    1, // [01]Right Shoulder Pitch
    2, // [02]Right Shoulder Roll
    3, // [03]Right Elbow Yaw
    4, // [04]Right Elbow Pitch
    5, // [05]Right Hip Yaw
    6, // [06]Right Hip Roll
    7, // [07]Right Hip Pitch
    8, // [08]Right Knee Pitch
    9, // [09]Right Ankle Pitch
    10, // [10]Right Ankle Roll
    0, // [11]None
    0, // [12]None
    0, // [13]None
    0  // [14]None
};

// L系統のサーボ回転方向補正(1:変更なし, -1:逆転)
int IXL_CW[IXL_MAX] = {
    1, // [00]Head Yaw
    -1, // [01]Left Shoulder Pitch
    1, // [02]Left Shoulder Roll
    1, // [03]Left Elbow Yaw
    1, // [04]Left Elbow Pitch
    1, // [05]Left Hip Yaw
    -1, // [06]Left Hip Roll
    -1, // [07]Left Hip Pitch
    1, // [08]Left Knee Pitch
    1, // [09]Left Ankle Pitch
    1, // [10]Left Ankle Roll
    -1, // [11]None
    -1, // [12]None
    -1, // [13]None
    -1  // [14]None
};

// R系統のサーボ回転方向補正(1:変更なし, -1:逆転)
int IXR_CW[IXR_MAX] = {
    1, // [00]Waist Yaw
    1, // [01]Right Shoulder Pitch
    1, // [02]Right Shoulder Roll
    1, // [03]Right Elbow Yaw
    1, // [04]Right Elbow Pitch
    1, // [05]Right Hip Yaw
    -1, // [06]Right Hip Roll
    1, // [07]Right Hip Pitch
    1, // [08]Right Knee Pitch
    1, // [09]Right Ankle Pitch
    1, // [10]Right Ankle Roll
    -1, // [11]None
    -1, // [12]None
    -1, // [13]None
    -1  // [14]None
};

// L系統のトリム値(degree)
float IXL_TRIM[IXL_MAX] = {
    0.00, // [00]Head Yaw
    -24.72, // [01]Left Shoulder Pitch
    -101.02, // [02]Left Shoulder Roll
    0.00, // [03]Left Elbow Yaw
    89.46, // [04]Left Elbow Pitch
    0.00, // [05]Left Hip Yaw
    0.00, // [06]Left Hip Roll
    -19.36, // [07]Left Hip Pitch
    -78.43, // [08]Left Knee Pitch
    -18.81, // [09]Left Ankle Pitch
    0.00, // [10]Left Ankle Roll
    0.00, // [11]None
    0.00, // [12]None
    0.00, // [13]None
    0.00  // [14]None
};

// R系統のトリム値(degree)
float IXR_TRIM[IXR_MAX] = {
    0.00, // [00]Waist Yaw
    3.00, // [01]Right Shoulder Pitch
    -87.11, // [02]Right Shoulder Roll
    0.00, // [03]Right Elbow Yaw
    91.10, // [04]Right Elbow Pitch
    0.00, // [05]Right Hip Yaw
    0.00, // [06]Right Hip Roll
    -14.51, // [07]Right Hip Pitch
    -70.45, // [08]Right Knee Pitch
    -9.25, // [09]Right Ankle Pitch
    0.00, // [10]Right Ankle Roll
    0.00, // [11]None
    0.00, // [12]None
    0.00, // [13]None
    0.00  // [14]None
};

// PWMサーボのスロットごとの設定(種類1/11のスロットと, PWM_PIN_SLOT/PCA9685_SLOT で指定したスロットで使う).
// パルス幅 = 中央 + サーボ側の角度 × (+90°のパルス − 中央) / 90. −90°は中央に対して対称(2×中央 − +90°のパルス).
// サーボ側の角度 = トリム + 指令の角度 × 回転方向. 上限/下限を超える指令は上限/下限で止める.

// L系統: 0degのパルス幅(us)
int IXL_PWM_CENTER[IXL_MAX] = {
    1500, // [00]None
    1500, // [01]None
    1500, // [02]None
    1500, // [03]None
    1500, // [04]None
    1500, // [05]None
    1500, // [06]None
    1500, // [07]None
    1500, // [08]None
    1500, // [09]None
    1500, // [10]None
    1500, // [11]None
    1500, // [12]None
    1500, // [13]None
    1500  // [14]None
};

// L系統: +90degのパルス幅(us). 中央より小さくすると逆回転
int IXL_PWM_P90[IXL_MAX] = {
    2500, // [00]None
    2500, // [01]None
    2500, // [02]None
    2500, // [03]None
    2500, // [04]None
    2500, // [05]None
    2500, // [06]None
    2500, // [07]None
    2500, // [08]None
    2500, // [09]None
    2500, // [10]None
    2500, // [11]None
    2500, // [12]None
    2500, // [13]None
    2500  // [14]None
};

// L系統: サーボ側の角度の上限(degree)
float IXL_PWM_MAX_DEG[IXL_MAX] = {
    90.0, // [00]None
    90.0, // [01]None
    90.0, // [02]None
    90.0, // [03]None
    90.0, // [04]None
    90.0, // [05]None
    90.0, // [06]None
    90.0, // [07]None
    90.0, // [08]None
    90.0, // [09]None
    90.0, // [10]None
    90.0, // [11]None
    90.0, // [12]None
    90.0, // [13]None
    90.0  // [14]None
};

// L系統: サーボ側の角度の下限(degree)
float IXL_PWM_MIN_DEG[IXL_MAX] = {
    -90.0, // [00]None
    -90.0, // [01]None
    -90.0, // [02]None
    -90.0, // [03]None
    -90.0, // [04]None
    -90.0, // [05]None
    -90.0, // [06]None
    -90.0, // [07]None
    -90.0, // [08]None
    -90.0, // [09]None
    -90.0, // [10]None
    -90.0, // [11]None
    -90.0, // [12]None
    -90.0, // [13]None
    -90.0  // [14]None
};

// R系統: 0degのパルス幅(us)
int IXR_PWM_CENTER[IXR_MAX] = {
    1500, // [00]None
    1500, // [01]None
    1500, // [02]None
    1500, // [03]None
    1500, // [04]None
    1500, // [05]None
    1500, // [06]None
    1500, // [07]None
    1500, // [08]None
    1500, // [09]None
    1500, // [10]None
    1500, // [11]None
    1500, // [12]None
    1500, // [13]None
    1500  // [14]None
};

// R系統: +90degのパルス幅(us). 中央より小さくすると逆回転
int IXR_PWM_P90[IXR_MAX] = {
    2500, // [00]None
    2500, // [01]None
    2500, // [02]None
    2500, // [03]None
    2500, // [04]None
    2500, // [05]None
    2500, // [06]None
    2500, // [07]None
    2500, // [08]None
    2500, // [09]None
    2500, // [10]None
    2500, // [11]None
    2500, // [12]None
    2500, // [13]None
    2500  // [14]None
};

// R系統: サーボ側の角度の上限(degree)
float IXR_PWM_MAX_DEG[IXR_MAX] = {
    90.0, // [00]None
    90.0, // [01]None
    90.0, // [02]None
    90.0, // [03]None
    90.0, // [04]None
    90.0, // [05]None
    90.0, // [06]None
    90.0, // [07]None
    90.0, // [08]None
    90.0, // [09]None
    90.0, // [10]None
    90.0, // [11]None
    90.0, // [12]None
    90.0, // [13]None
    90.0  // [14]None
};

// R系統: サーボ側の角度の下限(degree)
float IXR_PWM_MIN_DEG[IXR_MAX] = {
    -90.0, // [00]None
    -90.0, // [01]None
    -90.0, // [02]None
    -90.0, // [03]None
    -90.0, // [04]None
    -90.0, // [05]None
    -90.0, // [06]None
    -90.0, // [07]None
    -90.0, // [08]None
    -90.0, // [09]None
    -90.0, // [10]None
    -90.0, // [11]None
    -90.0, // [12]None
    -90.0, // [13]None
    -90.0  // [14]None
};

// PWM出力とMeridimスロットの対応表. SV_L(n)/SV_R(n)でL/R系統のn番スロットの指令に従う. SV_NONEは未使用.
// スロットのコマンドが1なら角度を出力, 0/2ならパルスを止める(通常以外のスロットは直前の出力を保持). トリムと回転方向はスロットの設定を使う.
// UARTのサーボと共有しないスロットは, IXL_MT/IXR_MTの種類を1(本体PWM)/11(PCA9685)にする(指令値をそのまま返す).
#define SV_L(n) (n)         // L系統のn番スロット
#define SV_R(n) (100 + (n)) // R系統のn番スロット
#define SV_NONE (-1)        // 未使用

// 本体PWMサーボ [0]:ピン25, [1]:ピン26 (PWM_PIN_MODE 1)
int PWM_PIN_SLOT[2] = {
    SV_NONE, // [00]ピン25
    SV_NONE  // [01]ピン26
};

// PCA9685 [枚][ch] (PWM_PIN_MODE 2)
int PCA9685_SLOT[2][16] = {
    {SV_NONE, SV_NONE, SV_NONE, SV_NONE, SV_NONE, SV_NONE, SV_NONE, SV_NONE, SV_NONE, SV_NONE, SV_NONE, SV_NONE, SV_NONE, SV_NONE, SV_NONE, SV_NONE}, // [0]1枚目 ch0-15
    {SV_NONE, SV_NONE, SV_NONE, SV_NONE, SV_NONE, SV_NONE, SV_NONE, SV_NONE, SV_NONE, SV_NONE, SV_NONE, SV_NONE, SV_NONE, SV_NONE, SV_NONE, SV_NONE}  // [1]2枚目 ch0-15
};

//-------------------------------------------------------------------------
//  固定値, マスターコマンド定義
//-------------------------------------------------------------------------
// 固定値, マスターコマンド定義
#define MCMD_TORQUE_ALL_OFF         0      // すべてのサーボトルクをオフにする(脱力)
#define MCMD_DUMMY_DATA             -32768 // SPI送受信用のダミーデータ判定用
#define MCMD_TEST_VALUE             -32767 // テスト用の仮設変数
#define MCMD_SENSOR_YAW_CALIB       10002  // センサの推定ヨー軸を現在値センターとしてリセット
#define MCMD_SENSOR_ALL_CALIB       10003  // センサの3軸について現在値を原点としてリセット
#define MCMD_ERR_CLEAR_SERVO_ID     10004  // 通信エラーのサーボのIDをクリア(MRD_ERR_l)
#define MCMD_BOARD_TRANSMIT_ACTIVE  10005  // ボードが定刻で送信を行うモード(PC側が受信待ち). LITEはこのモードだけ
#define MCMD_BOARD_TRANSMIT_PASSIVE 10006  // ボードが受信を待ち返信するモード(PC側が定刻送信). LITEは未対応(受け付けるだけ)
#define MCMD_FRAMETIMER_RESET       10007  // フレームタイマーを現在時刻にリセット
#define MCMD_BOARD_STOP_DURING      10008  // ボードの末端処理を[MRD_STOP_MS_IDX]の値(ms)だけ止める
#define MCMD_EEPROM_ENTER_WRITE     10009  // EEPROM書き込みモードのスタート
#define MCMD_EEPROM_EXIT_WRITE      10010  // EEPROM書き込みモードの終了
#define MCMD_EEPROM_ENTER_READ      10011  // EEPROM読み出しモードのスタート
#define MCMD_EEPROM_EXIT_READ       10012  // EEPROM読み出しモードの終了
#define MCMD_SDCARD_ENTER_WRITE     10013  // SDCARD書き込みモードのスタート
#define MCMD_SDCARD_EXIT_WRITE      10014  // SDCARD書き込みモードの終了
#define MCMD_SDCARD_ENTER_READ      10015  // SDCARD読み出しモードのスタート
#define MCMD_SDCARD_EXIT_READ       10016  // SDCARD読み出しモードの終了
#define MCMD_START_TRIM_SETTING     10100  // トリム設定モードに入る(Meridian_console.py連携)
#define MCMD_EEPROM_SAVE_TRIM       10101  // 現在の姿勢をトリム値としてEEPROMに書き込む
#define MCMD_EEPROM_LOAD_TRIM       10102  // EEPROMのトリム値をサーボに反映する
#define MCMD_EEPROM_BOARDTOPC_DATA0 10200  // EEPROMの[0][*]をボードからPCにMeridimで送信する(10200+p: ページp, p=0-15)
#define MCMD_EEPROM_BOARDTOPC_DATA1 10201  // EEPROMの[1][*]をボードからPCにMeridimで送信する
#define MCMD_EEPROM_BOARDTOPC_DATA2 10202  // EEPROMの[2][*]をボードからPCにMeridimで送信する
#define MCMD_EEPROM_PCTOBOARD_DATA0 10300  // EEPROM用の[0][*]をPCからボードにMeridimで送信する(10300+p: [2]-[87]をページpに書く)
#define MCMD_EEPROM_PCTOBOARD_DATA1 10301  // EEPROM用の[1][*]をPCからボードにMeridimで送信する
#define MCMD_EEPROM_PCTOBOARD_DATA2 10302  // EEPROM用の[2][*]をPCからボードにMeridimで送信する
#define MCMD_BOARD_RESTART          10400  // ボードを再起動する(全サーボのスロットのコマンドが0のときだけ. 拒否時は10400をそのまま返す)

#define MCMD_NAK 32766 // コマンド実行の失敗を応答
#define MCMD_ACK 32767 // コマンド実行の成功を応答

//-------------------------------------------------------------------------
//  Meridim90 配列アクセス対応キー
//-------------------------------------------------------------------------
#define MRD_MASTER        0  // マスターコマンド
#define MRD_SEQ           1  // シーケンス番号
#define MRD_ACC_X         2  // 加速度センサX値
#define MRD_ACC_Y         3  // 加速度センサY値
#define MRD_ACC_Z         4  // 加速度センサZ値
#define MRD_GYRO_X        5  // ジャイロセンサX値
#define MRD_GYRO_Y        6  // ジャイロセンサY値
#define MRD_GYRO_Z        7  // ジャイロセンサZ値
#define MRD_MAG_X         8  // 磁気コンパスX値
#define MRD_MAG_Y         9  // 磁気コンパスY値
#define MRD_MAG_Z         10 // 磁気コンパスZ値
#define MRD_TEMP          11 // 温度センサ値
#define MRD_DIR_ROLL      12 // DMP推定ロール方向値
#define MRD_DIR_PITCH     13 // DMP推定ピッチ方向値
#define MRD_DIR_YAW       14 // DMP推定ヨー方向値
#define MRD_PAD_BUTTONS   15 // リモコンの基本ボタン値
#define MRD_PAD_STICK_L   16 // リモコンの左スティックアナログ値
#define MRD_PAD_STICK_R   17 // リモコンの右スティックアナログ値
#define MRD_PAD_L2R2VAL   18 // リモコンのL2R2ボタンアナログ値
#define MRD_MOTION_FRAMES 19 // モーション設定のフレーム数
#define MRD_STOP_MS_IDX   19 // ボードを止める時間(ms)を入れるMeridimの番号(MCMD_BOARD_STOP_DURINGで使う)
#define C_HEAD_Y_CMD      20 // 頭ヨーのコマンド
#define C_HEAD_Y_VAL      21 // 頭ヨーの値
#define L_SHOULDER_P_CMD  22 // 左肩ピッチのコマンド
#define L_SHOULDER_P_VAL  23 // 左肩ピッチの値
#define L_SHOULDER_R_CMD  24 // 左肩ロールのコマンド
#define L_SHOULDER_R_VAL  25 // 左肩ロールの値
#define L_ELBOW_Y_CMD     26 // 左肘ヨーのコマンド
#define L_ELBOW_Y_VAL     27 // 左肘ヨーの値
#define L_ELBOW_P_CMD     28 // 左肘ピッチのコマンド
#define L_ELBOW_P_VAL     29 // 左肘ピッチの値
#define L_HIPJOINT_Y_CMD  30 // 左股ヨーのコマンド
#define L_HIPJOINT_Y_VAL  31 // 左股ヨーの値
#define L_HIPJOINT_R_CMD  32 // 左股ロールのコマンド
#define L_HIPJOINT_R_VAL  33 // 左股ロールの値
#define L_HIPJOINT_P_CMD  34 // 左股ピッチのコマンド
#define L_HIPJOINT_P_VAL  35 // 左股ピッチの値
#define L_KNEE_P_CMD      36 // 左膝ピッチのコマンド
#define L_KNEE_P_VAL      37 // 左膝ピッチの値
#define L_ANKLE_P_CMD     38 // 左足首ピッチのコマンド
#define L_ANKLE_P_VAL     39 // 左足首ピッチの値
#define L_ANKLE_R_CMD     40 // 左足首ロールのコマンド
#define L_ANKLE_R_VAL     41 // 左足首ロールの値
#define L_SERVO_IX11_CMD  42 // 追加サーボ用のコマンド
#define L_SERVO_IX11_VAL  43 // 追加サーボ用の値
#define L_SERVO_IX12_CMD  44 // 追加サーボ用のコマンド
#define L_SERVO_IX12_VAL  45 // 追加サーボ用の値
#define L_SERVO_IX13_CMD  46 // 追加サーボ用のコマンド
#define L_SERVO_IX13_VAL  47 // 追加サーボ用の値
#define L_SERVO_IX14_CMD  48 // 追加サーボ用のコマンド
#define L_SERVO_IX14_VAL  49 // 追加サーボ用の値

#define C_WAIST_Y_CMD    50 // 腰ヨーのコマンド
#define C_WAIST_Y_VAL    51 // 腰ヨーの値
#define R_SHOULDER_P_CMD 52 // 右肩ピッチのコマンド
#define R_SHOULDER_P_VAL 53 // 右肩ピッチの値
#define R_SHOULDER_R_CMD 54 // 右肩ロールのコマンド
#define R_SHOULDER_R_VAL 55 // 右肩ロールの値
#define R_ELBOW_Y_CMD    56 // 右肘ヨーのコマンド
#define R_ELBOW_Y_VAL    57 // 右肘ヨーの値
#define R_ELBOW_P_CMD    58 // 右肘ピッチのコマンド
#define R_ELBOW_P_VAL    59 // 右肘ピッチの値
#define R_HIPJOINT_Y_CMD 60 // 右股ヨーのコマンド
#define R_HIPJOINT_Y_VAL 61 // 右股ヨーの値
#define R_HIPJOINT_R_CMD 62 // 右股ロールのコマンド
#define R_HIPJOINT_R_VAL 63 // 右股ロールの値
#define R_HIPJOINT_P_CMD 64 // 右股ピッチのコマンド
#define R_HIPJOINT_P_VAL 65 // 右股ピッチの値
#define R_KNEE_P_CMD     66 // 右膝ピッチのコマンド
#define R_KNEE_P_VAL     67 // 右膝ピッチの値
#define R_ANKLE_P_CMD    68 // 右足首ピッチのコマンド
#define R_ANKLE_P_VAL    69 // 右足首ピッチの値
#define R_ANKLE_R_CMD    70 // 右足首ロールのコマンド
#define R_ANKLE_R_VAL    71 // 右足首ロールの値
#define R_SERVO_IX11_CMD 72 // 追加テスト用のコマンド
#define R_SERVO_IX11_VAL 73 // 追加テスト用の値
#define R_SERVO_IX12_CMD 74 // 追加テスト用のコマンド
#define R_SERVO_IX12_VAL 75 // 追加テスト用の値
#define R_SERVO_IX13_CMD 76 // 追加テスト用のコマンド
#define R_SERVO_IX13_VAL 77 // 追加テスト用の値
#define R_SERVO_IX14_CMD 78 // 追加テスト用のコマンド
#define R_SERVO_IX14_VAL 79 // 追加テスト用の値

#define MRD_USERDATA_80 80 // ユーザー定義用
#define MRD_USERDATA_81 81 // ユーザー定義用
#define MRD_USERDATA_82 82 // ユーザー定義用
#define MRD_USERDATA_83 83 // ユーザー定義用
#define MRD_USERDATA_84 84 // ユーザー定義用
#define MRD_USERDATA_85 85 // ユーザー定義用
#define MRD_USERDATA_86 86 // ユーザー定義用
#define MRD_USERDATA_87 87 // ユーザー定義用

// エラービット MRD_ERR_CODEの上位8bit分
#define ERRBIT_15_ESP_PC       15 // ESP32 → PC のUDP受信エラー (0:エラーなし、1:エラー検出)
#define ERRBIT_14_PC_ESP       14 // PC → ESP32 のUDP受信エラー
#define ERRBIT_13_ESP_TSY      13 // ESP32 → TeensyのSPI受信エラー
#define ERRBIT_12_TSY_ESP      12 // Teensy → ESP32 のSPI受信エラー
#define ERRBIT_11_BOARD_DELAY  11 // Teensy or ESP32の処理ディレイ (末端で捕捉. フレームが時間内に終わらなかった)
#define ERRBIT_10_UDP_ESP_SKIP 10 // PC → ESP32 のUDPフレームスキップエラー
#define ERRBIT_9_BOARD_SKIP    9  // PC → ESP32 → Teensy のフレームスキップエラー(末端で捕捉)
#define ERRBIT_8_PC_SKIP       8  // Teensy → ESP32 → PC のフレームスキップエラー(末端で捕捉)

#endif // __MERIDIAN_CONFIG__

/*MERIDIAN_LAST_PRESET "KHR_3HV"*/

/*MERIDIAN_PRESETS_BEGIN
{
  "ESP32_TEST": {
    "configValues": {
      "MRDM_LEN": 90,
      "FRAME_DURATION": 10,
      "CHARGE_TIME": 200,
      "MRD_L_ORIGIDX": 20,
      "MRD_R_ORIGIDX": 50,
      "MRD_SERVO_SLOTS": 15,
      "MOUNT_SD": 0,
      "MOUNT_IMUAHRS": "NO_IMU",
      "MOUNT_PAD": "PC",
      "MOUNT_INA226": 0,
      "INA226_ADDR": 64,
      "INA226_SHUNT_MOHM": 100,
      "INA226_INTERVAL": 10,
      "MODE_ESP32_STANDALONE": 1,
      "MRD_BOARD_SERVO_IF": "0",
      "MODE_UDP_RECEIVE": 1,
      "MODE_UDP_SEND": 1,
      "MODE_UDP_PASSIVE": 0,
      "UDP_TIMEOUT": 4,
      "UDP_POLL_US": 100,
      "UDP_FAILSAFE_MS": 0,
      "UDP_SELF_SPEED": 60,
      "EEPROM_SIZE": 2880,
      "EEPROM_SET": 1,
      "EEPROM_LOAD": 0,
      "EEPROM_DUMP": 0,
      "EEPROM_STYLE": "Dec",
      "CHECK_SD_RW": 0,
      "CHECK_EEPROM_RW": 1,
      "MONITOR_FRAME_DELAY": 0,
      "MONITOR_UDP_TIMEOUT": 1,
      "MONITOR_FLOW": 0,
      "MONITOR_ERR_SERVO": 0,
      "MONITOR_ERR_ALL": 0,
      "MONITOR_SEQ": 0,
      "MONITOR_PAD": 0,
      "MONITOR_SUPPRESS_DURATION": 8000,
      "I2C0_SPEED": 400000,
      "IMUAHRS_INTERVAL": 10,
      "SPI0_SPEED": 30000000,
      "SERIAL_PC_BPS": 921600,
      "SERIAL_PC_TIMEOUT": 2000,
      "PAD_INIT_TIMEOUT": 10000,
      "PAD_INTERVAL": 10,
      "PAD_BUTTON_MERGE": 1,
      "PAD_GENERALIZE": 1,
      "PAD_SBDBT_BPS": 2400,
      "PAD_SBDBT_TIMEOUT": 0,
      "PIN_PAD_RX": 34,
      "PAD_I2C": "1",
      "MOUNT_SERVO_TYPE_L": "0",
      "SERVO_BAUDRATE_L": "115200",
      "SERVO_TIMEOUT_L": "4",
      "IXL_MAX": 15,
      "MOUNT_SERVO_TYPE_L2": "0",
      "SERVO_BAUDRATE_L2": 1000000,
      "MOUNT_SERVO_TYPE_R": "0",
      "SERVO_BAUDRATE_R": "115200",
      "SERVO_TIMEOUT_R": "4",
      "IXR_MAX": 15,
      "MOUNT_SERVO_TYPE_R2": "0",
      "SERVO_BAUDRATE_R2": 1000000,
      "SERVO_LOST_ERR_WAIT": 6,
      "SERVO_ICS_PER_FRAME": 15,
      "SERVO_PMX_PER_FRAME": 15,
      "SERVO_DXL1_READ_PER_FRAME": 15,
      "SERVO_DXL1_SEND_PER_FRAME": 15,
      "SERVO_DXL2_READ_PER_FRAME": 15,
      "SERVO_DXL2_SEND_PER_FRAME": 15,
      "SERVO_FTC_READ_PER_FRAME": 15,
      "SERVO_FTC_SEND_PER_FRAME": 15,
      "SERVO_FTB_READ_PER_FRAME": 8,
      "SERVO_FTB_SEND_PER_FRAME": 15,
      "SERVO_HTC_PER_FRAME": 1,
      "SERVO_STEP_MAX": 15,
      "SERVO_MOTION_FRAMES_MAX": 1000,
      "SERVO_UNMOUNT_REPLY": "0",
      "PWM_PIN_MODE": "0",
      "PIN_PWM_0": 25,
      "PIN_PWM_1": 26,
      "PIN_I2C1_SDA": 25,
      "PIN_I2C1_SCL": 26,
      "I2C1_SPEED": "400000",
      "PCA9685_NUM": "1",
      "PCA9685_ADDR_0": 64,
      "PCA9685_ADDR_1": 65,
      "PCA9685_OSC_HZ": 25000000,
      "MODE_ETHER": 0,
      "MODE_FIXED_IP": 0,
      "EEPROM_PROTECT": 0
    },
    "servoArrays": {
      "IXL_MT": [
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0
      ],
      "IXR_MT": [
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0
      ],
      "IXL_ID": [
        0,
        1,
        2,
        3,
        4,
        5,
        6,
        7,
        8,
        9,
        10,
        0,
        0,
        0,
        0
      ],
      "IXR_ID": [
        0,
        1,
        2,
        3,
        4,
        5,
        6,
        7,
        8,
        9,
        10,
        0,
        0,
        0,
        0
      ],
      "IXL_CW": [
        1,
        1,
        1,
        1,
        1,
        1,
        1,
        1,
        1,
        1,
        1,
        -1,
        -1,
        -1,
        -1
      ],
      "IXR_CW": [
        1,
        1,
        1,
        1,
        1,
        1,
        1,
        1,
        1,
        1,
        1,
        -1,
        -1,
        -1,
        -1
      ],
      "IXL_TRIM": [
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0
      ],
      "IXR_TRIM": [
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0
      ],
      "IXL_PARTS": [
        "None",
        "None",
        "None",
        "None",
        "None",
        "None",
        "None",
        "None",
        "None",
        "None",
        "None",
        "None",
        "None",
        "None",
        "None"
      ],
      "IXR_PARTS": [
        "None",
        "None",
        "None",
        "None",
        "None",
        "None",
        "None",
        "None",
        "None",
        "None",
        "None",
        "None",
        "None",
        "None",
        "None"
      ],
      "IXL_PWM_CENTER": [
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500
      ],
      "IXR_PWM_CENTER": [
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500
      ],
      "IXL_PWM_P90": [
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500
      ],
      "IXR_PWM_P90": [
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500
      ],
      "IXL_PWM_MAX_DEG": [
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90
      ],
      "IXR_PWM_MAX_DEG": [
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90
      ],
      "IXL_PWM_MIN_DEG": [
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90
      ],
      "IXR_PWM_MIN_DEG": [
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90
      ],
      "PWM_PIN_SLOT": [
        "SV_NONE",
        "SV_NONE"
      ],
      "PCA9685_SLOT": [
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE"
      ],
      "SERVO_LINK": [
        [
          "SV_NONE",
          "SV_NONE",
          "1"
        ]
      ]
    },
    "collapsed": [
      "EEPROM Settings",
      "Meridim Basic Settings",
      "Check Mode",
      "Serial Monitoring",
      "I2C / SPI / Serial Settings",
      "Joypad Settings",
      "Servo Settings",
      "Servo Arrays (MT / ID / CW / TRIM)",
      "PWM Servos",
      "Servo Link"
    ]
  },
  "BOARD_TEST(One Servo)": {
    "configValues": {
      "MRDM_LEN": 90,
      "FRAME_DURATION": 10,
      "CHARGE_TIME": 200,
      "MRD_L_ORIGIDX": 20,
      "MRD_R_ORIGIDX": 50,
      "MRD_SERVO_SLOTS": 15,
      "MOUNT_SD": 0,
      "MOUNT_IMUAHRS": "NO_IMU",
      "MOUNT_PAD": "PC",
      "MOUNT_INA226": 0,
      "INA226_ADDR": 64,
      "INA226_SHUNT_MOHM": 100,
      "INA226_INTERVAL": 10,
      "MODE_ESP32_STANDALONE": 0,
      "MRD_BOARD_SERVO_IF": "1",
      "MODE_UDP_RECEIVE": 1,
      "MODE_UDP_SEND": 1,
      "UDP_TIMEOUT": 4,
      "UDP_FAILSAFE_MS": 0,
      "EEPROM_SIZE": 2880,
      "EEPROM_SET": 1,
      "EEPROM_LOAD": 0,
      "EEPROM_DUMP": 0,
      "EEPROM_STYLE": "Dec",
      "CHECK_SD_RW": 0,
      "CHECK_EEPROM_RW": 0,
      "MONITOR_FRAME_DELAY": 1,
      "MONITOR_UDP_TIMEOUT": 1,
      "MONITOR_FLOW": 0,
      "MONITOR_ERR_SERVO": 0,
      "MONITOR_ERR_ALL": 0,
      "MONITOR_SEQ": 0,
      "MONITOR_PAD": 0,
      "MONITOR_SUPPRESS_DURATION": 8000,
      "I2C0_SPEED": 400000,
      "IMUAHRS_INTERVAL": 10,
      "SPI0_SPEED": 30000000,
      "SERIAL_PC_BPS": 921600,
      "SERIAL_PC_TIMEOUT": 2000,
      "PAD_INIT_TIMEOUT": 10000,
      "PAD_INTERVAL": 10,
      "PAD_BUTTON_MERGE": 1,
      "PAD_GENERALIZE": 1,
      "MOUNT_SERVO_TYPE_L": "43",
      "SERVO_BAUDRATE_L": 1250000,
      "SERVO_TIMEOUT_L": 2,
      "IXL_MAX": 15,
      "MOUNT_SERVO_TYPE_L2": "0",
      "SERVO_BAUDRATE_L2": 1000000,
      "MOUNT_SERVO_TYPE_R": "0",
      "SERVO_BAUDRATE_R": 1250000,
      "SERVO_TIMEOUT_R": 2,
      "IXR_MAX": 15,
      "MOUNT_SERVO_TYPE_R2": "0",
      "SERVO_BAUDRATE_R2": 1000000,
      "SERVO_LOST_ERR_WAIT": 6,
      "SERVO_ICS_PER_FRAME": 15,
      "SERVO_PMX_PER_FRAME": 15,
      "SERVO_DXL1_READ_PER_FRAME": 15,
      "SERVO_DXL1_SEND_PER_FRAME": 15,
      "SERVO_DXL2_READ_PER_FRAME": 15,
      "SERVO_DXL2_SEND_PER_FRAME": 15,
      "SERVO_FTC_READ_PER_FRAME": 15,
      "SERVO_FTC_SEND_PER_FRAME": 15,
      "SERVO_FTB_READ_PER_FRAME": 8,
      "SERVO_FTB_SEND_PER_FRAME": 15,
      "SERVO_HTC_PER_FRAME": 1,
      "SERVO_STEP_MAX": 15,
      "SERVO_MOTION_FRAMES_MAX": 1000,
      "SERVO_UNMOUNT_REPLY": "0",
      "PWM_PIN_MODE": "0",
      "PIN_PWM_0": 25,
      "PIN_PWM_1": 26,
      "PIN_I2C1_SDA": 25,
      "PIN_I2C1_SCL": 26,
      "I2C1_SPEED": "400000",
      "PCA9685_NUM": "1",
      "PCA9685_ADDR_0": 64,
      "PCA9685_ADDR_1": 65,
      "PCA9685_OSC_HZ": 25000000,
      "MODE_ETHER": 0,
      "MODE_FIXED_IP": 0,
      "EEPROM_PROTECT": 0
    },
    "servoArrays": {
      "IXL_MT": [
        43,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0
      ],
      "IXR_MT": [
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0
      ],
      "IXL_ID": [
        0,
        1,
        2,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0
      ],
      "IXR_ID": [
        0,
        1,
        2,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0
      ],
      "IXL_CW": [
        1,
        1,
        1,
        -1,
        -1,
        -1,
        -1,
        -1,
        -1,
        -1,
        -1,
        -1,
        -1,
        -1,
        -1
      ],
      "IXR_CW": [
        1,
        1,
        1,
        -1,
        -1,
        -1,
        -1,
        -1,
        -1,
        -1,
        -1,
        -1,
        -1,
        -1,
        -1
      ],
      "IXL_TRIM": [
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0
      ],
      "IXR_TRIM": [
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0
      ],
      "IXL_PARTS": [
        "None",
        "None",
        "None",
        "None",
        "None",
        "None",
        "None",
        "None",
        "None",
        "None",
        "None",
        "None",
        "None",
        "None",
        "None"
      ],
      "IXR_PARTS": [
        "None",
        "None",
        "None",
        "None",
        "None",
        "None",
        "None",
        "None",
        "None",
        "None",
        "None",
        "None",
        "None",
        "None",
        "None"
      ],
      "IXL_PWM_CENTER": [
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500
      ],
      "IXR_PWM_CENTER": [
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500
      ],
      "IXL_PWM_P90": [
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500
      ],
      "IXR_PWM_P90": [
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500
      ],
      "IXL_PWM_MAX_DEG": [
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90
      ],
      "IXR_PWM_MAX_DEG": [
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90
      ],
      "IXL_PWM_MIN_DEG": [
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90
      ],
      "IXR_PWM_MIN_DEG": [
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90
      ],
      "PWM_PIN_SLOT": [
        "SV_NONE",
        "SV_NONE"
      ],
      "PCA9685_SLOT": [
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE"
      ],
      "SERVO_LINK": []
    },
    "collapsed": [
      "EEPROM Settings",
      "Meridim Basic Settings",
      "Check Mode",
      "Serial Monitoring",
      "I2C / SPI / Serial Settings",
      "Joypad Settings",
      "PWM Servos",
      "Servo Link"
    ]
  },
  "KHR_3HV": {
    "configValues": {
      "MRDM_LEN": 90,
      "FRAME_DURATION": 10,
      "CHARGE_TIME": 200,
      "MRD_L_ORIGIDX": 20,
      "MRD_R_ORIGIDX": 50,
      "MRD_SERVO_SLOTS": 15,
      "MOUNT_SD": 1,
      "MOUNT_IMUAHRS": "BNO055_AHRS",
      "MOUNT_PAD": "PC",
      "MOUNT_INA226": 0,
      "INA226_ADDR": 64,
      "INA226_SHUNT_MOHM": 100,
      "INA226_INTERVAL": 10,
      "MODE_ESP32_STANDALONE": 0,
      "MRD_BOARD_SERVO_IF": "1",
      "MODE_UDP_RECEIVE": 1,
      "MODE_UDP_SEND": 1,
      "MODE_UDP_PASSIVE": 0,
      "UDP_TIMEOUT": 4,
      "UDP_POLL_US": 100,
      "UDP_FAILSAFE_MS": 0,
      "UDP_SELF_SPEED": 60,
      "EEPROM_SIZE": 2880,
      "EEPROM_SET": 1,
      "EEPROM_LOAD": 1,
      "EEPROM_DUMP": 0,
      "EEPROM_STYLE": "Dec",
      "CHECK_SD_RW": 1,
      "CHECK_EEPROM_RW": 0,
      "MONITOR_FRAME_DELAY": 1,
      "MONITOR_UDP_TIMEOUT": 1,
      "MONITOR_FLOW": 0,
      "MONITOR_ERR_SERVO": 0,
      "MONITOR_ERR_ALL": 0,
      "MONITOR_SEQ": 0,
      "MONITOR_PAD": 0,
      "MONITOR_SUPPRESS_DURATION": 8000,
      "I2C0_SPEED": 400000,
      "IMUAHRS_INTERVAL": 10,
      "SPI0_SPEED": 30000000,
      "SERIAL_PC_BPS": 921600,
      "SERIAL_PC_TIMEOUT": 2000,
      "PAD_INIT_TIMEOUT": 10000,
      "PAD_INTERVAL": 10,
      "PAD_BUTTON_MERGE": 1,
      "PAD_GENERALIZE": 1,
      "PAD_SBDBT_BPS": 2400,
      "PAD_SBDBT_TIMEOUT": 0,
      "PIN_PAD_RX": 34,
      "PAD_I2C": "1",
      "MOUNT_SERVO_TYPE_L": "43",
      "SERVO_BAUDRATE_L": 1250000,
      "SERVO_TIMEOUT_L": 2,
      "IXL_MAX": 15,
      "MOUNT_SERVO_TYPE_L2": "0",
      "SERVO_BAUDRATE_L2": 1000000,
      "MOUNT_SERVO_TYPE_R": "43",
      "SERVO_BAUDRATE_R": 1250000,
      "SERVO_TIMEOUT_R": 2,
      "IXR_MAX": 15,
      "MOUNT_SERVO_TYPE_R2": "0",
      "SERVO_BAUDRATE_R2": 1000000,
      "SERVO_LOST_ERR_WAIT": 6,
      "SERVO_ICS_PER_FRAME": 15,
      "SERVO_PMX_PER_FRAME": 15,
      "SERVO_DXL1_READ_PER_FRAME": 15,
      "SERVO_DXL1_SEND_PER_FRAME": 15,
      "SERVO_DXL2_READ_PER_FRAME": 15,
      "SERVO_DXL2_SEND_PER_FRAME": 15,
      "SERVO_FTC_READ_PER_FRAME": 15,
      "SERVO_FTC_SEND_PER_FRAME": 15,
      "SERVO_FTB_READ_PER_FRAME": 8,
      "SERVO_FTB_SEND_PER_FRAME": 15,
      "SERVO_HTC_PER_FRAME": 1,
      "SERVO_STEP_MAX": 15,
      "SERVO_MOTION_FRAMES_MAX": 1000,
      "SERVO_UNMOUNT_REPLY": "0",
      "PWM_PIN_MODE": "0",
      "PIN_PWM_0": 25,
      "PIN_PWM_1": 26,
      "PIN_I2C1_SDA": 25,
      "PIN_I2C1_SCL": 26,
      "I2C1_SPEED": "400000",
      "PCA9685_NUM": "1",
      "PCA9685_ADDR_0": 64,
      "PCA9685_ADDR_1": 65,
      "PCA9685_OSC_HZ": 25000000,
      "MODE_ETHER": 0,
      "MODE_FIXED_IP": 0,
      "EEPROM_PROTECT": 0
    },
    "servoArrays": {
      "IXL_MT": [
        43,
        43,
        43,
        43,
        43,
        43,
        43,
        43,
        43,
        43,
        43,
        0,
        0,
        0,
        0
      ],
      "IXR_MT": [
        43,
        43,
        43,
        43,
        43,
        43,
        43,
        43,
        43,
        43,
        43,
        0,
        0,
        0,
        0
      ],
      "IXL_ID": [
        0,
        1,
        2,
        3,
        4,
        5,
        6,
        7,
        8,
        9,
        10,
        0,
        0,
        0,
        0
      ],
      "IXR_ID": [
        0,
        1,
        2,
        3,
        4,
        5,
        6,
        7,
        8,
        9,
        10,
        0,
        0,
        0,
        0
      ],
      "IXL_CW": [
        1,
        -1,
        1,
        1,
        1,
        1,
        -1,
        -1,
        1,
        1,
        1,
        -1,
        -1,
        -1,
        -1
      ],
      "IXR_CW": [
        1,
        1,
        1,
        1,
        1,
        1,
        -1,
        1,
        1,
        1,
        1,
        -1,
        -1,
        -1,
        -1
      ],
      "IXL_TRIM": [
        0,
        -24.72,
        -101.02,
        0,
        89.46,
        0,
        0,
        -19.36,
        -78.43,
        -18.81,
        0,
        0,
        0,
        0,
        0
      ],
      "IXR_TRIM": [
        0,
        3,
        -87.11,
        0,
        91.1,
        0,
        0,
        -14.51,
        -70.45,
        -9.25,
        0,
        0,
        0,
        0,
        0
      ],
      "IXL_PARTS": [
        "Head Yaw",
        "Left Shoulder Pitch",
        "Left Shoulder Roll",
        "Left Elbow Yaw",
        "Left Elbow Pitch",
        "Left Hip Yaw",
        "Left Hip Roll",
        "Left Hip Pitch",
        "Left Knee Pitch",
        "Left Ankle Pitch",
        "Left Ankle Roll",
        "None",
        "None",
        "None",
        "None"
      ],
      "IXR_PARTS": [
        "Waist Yaw",
        "Right Shoulder Pitch",
        "Right Shoulder Roll",
        "Right Elbow Yaw",
        "Right Elbow Pitch",
        "Right Hip Yaw",
        "Right Hip Roll",
        "Right Hip Pitch",
        "Right Knee Pitch",
        "Right Ankle Pitch",
        "Right Ankle Roll",
        "None",
        "None",
        "None",
        "None"
      ],
      "IXL_PWM_CENTER": [
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500
      ],
      "IXR_PWM_CENTER": [
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500,
        1500
      ],
      "IXL_PWM_P90": [
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500
      ],
      "IXR_PWM_P90": [
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500,
        2500
      ],
      "IXL_PWM_MAX_DEG": [
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90
      ],
      "IXR_PWM_MAX_DEG": [
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90,
        90
      ],
      "IXL_PWM_MIN_DEG": [
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90
      ],
      "IXR_PWM_MIN_DEG": [
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90,
        -90
      ],
      "PWM_PIN_SLOT": [
        "SV_NONE",
        "SV_NONE"
      ],
      "PCA9685_SLOT": [
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE",
        "SV_NONE"
      ],
      "SERVO_LINK": []
    },
    "collapsed": [
      "Meridim Basic Settings",
      "Serial Monitoring",
      "I2C / SPI / Serial Settings",
      "Joypad Settings",
      "PWM Servos",
      "Servo Link"
    ]
  }
}
MERIDIAN_PRESETS_END*/

/*MERIDIAN_COLLAPSED ["Meridim Basic Settings","Serial Monitoring","I2C / SPI / Serial Settings","Joypad Settings","PWM Servos","Servo Link"]*/
