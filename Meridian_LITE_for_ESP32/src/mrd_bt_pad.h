#ifndef __MERIDIAN_BT_PAD_H__
#define __MERIDIAN_BT_PAD_H__

// ヘッダファイルの読み込み
#include "config.h"
#include "main.h"
#include "mrd_servo.h" // ICSサーボ(KRR5FHの受信機はR系統のICSの線につなぐ)

// ライブラリ導入
#include <ESP32Wiimote.h> // Wiiコントローラー
ESP32Wiimote wiimote;

// リモコン受信ボタンデータの変換テーブル
constexpr unsigned short PAD_TABLE_WIIMOTE_SOLO[16] = {
    0x1000, 0x0080, 0x0000, 0x0010, 0x0200, 0x0400, 0x0100, 0x0800,
    0x0000, 0x0000, 0x0000, 0x0000, 0x0008, 0x0001, 0x0002, 0x0004};
constexpr unsigned short PAD_TABLE_WIIMOTE_ORIG[16] = {
    0x0100, 0x0200, 0x0400, 0x0800, 0x1000, 0x0000, 0x0000, 0x0000,
    0x0001, 0x0002, 0x0004, 0x0008, 0x0010, 0x0000, 0x0000, 0x0080};
constexpr unsigned short PAD_TABLE_KRC5FH_TO_COMMON[16] = { //
    0, 64, 32, 128, 1, 4, 2, 8, 1024, 4096, 512, 2048, 16, 64, 32, 256};

//==================================================================================================
//  タイプ別のJOYPAD読み込み処理
//==================================================================================================

//----------------------------------------------------------------------
// KRC-5FHの読み込み
//----------------------------------------------------------------------

/// @brief KRC-5FHのボタンのデータを, PS準拠の並びに変換する(PAD_GENERALIZE).
///        左側十字ボタン全部押しは select, 右側十字ボタン全部押しは start とみなす.
/// @param a_btn 受信機からのボタンのデータ.
/// @return PS準拠のボタンのデータ.
static unsigned short mrd_krc_buttons_common(int a_btn) {
  unsigned short common_tmp = 0;
  if ((a_btn & 15) == 15) { // 左側十字ボタン全部押しなら select押下とみなす
    common_tmp += 1;
    a_btn &= 0b1111111111110000; // 左十字ボタンのクリア
  }
  if ((a_btn & 368) == 368) { // 右側十字ボタン全部押しなら start押下とみなす
    common_tmp += 8;
    a_btn &= 0b1111111010001111; // 右十字ボタンのクリア
  }
  for (int i = 0; i < 16; i++) { // ボタン値の変換(一般化)
    if (PAD_TABLE_KRC5FH_TO_COMMON[i] & a_btn) {
      common_tmp |= uint16_t(1 << i);
    }
  }
  common_tmp &= ~0x0006; // 2と4のビットのクリア(謎のデータ調整)
  return common_tmp;
}

/// @brief KRC-5FHのアナログ入力を -127〜127 にする(PAD_GENERALIZE). 4つとも0なら0のまま.
/// @param a_raw 受信機からのアナログ入力(4つ).
/// @param a_out 変換した値(4つ. 0で初期化しておくこと).
static void mrd_krc_analog(const int *a_raw, int8_t *a_out) {
  if (a_raw[0] + a_raw[1] + a_raw[2] + a_raw[3]) {
    for (int i = 0; i < 4; i++) {
      // intで計算して範囲内に収めてからint8_tにする(int8_tで計算すると最大値付近で桁あふれする)
      a_out[i] = int8_t(constrain((int(a_raw[i]) - 62) * 4, -127, 127));
    }
  }
}

/// @brief KRC-5FHジョイパッドからデータを読み取り, 指定された間隔でデータを更新する.
/// @param a_interval 読み取り間隔(ミリ秒).
/// @param a_ics 受信機をつないだICSの系統(R系統).
/// @return 更新されたジョイパッドの状態を64ビット整数で返す. 間隔の途中は前回の値.
uint64_t mrd_pad_read_krc(uint a_interval, IcsBaseClass &a_ics) {
  static uint64_t pre_val_tmp = 0;        // 前回の値を保持する静的変数
  static unsigned long last_time_tmp = 0; // 最後に読んだ時間を記録
  const unsigned long current_time_tmp = millis();
  if (current_time_tmp - last_time_tmp < a_interval) {
    return pre_val_tmp;
  }

  unsigned short krr_btn_tmp;        // krrからのボタン入力データ
  int krr_analog_tmp[4];             // krrからのアナログ入力データ
  unsigned short pad_common_tmp = 0; // PS準拠に変換後のボタンデータ
  int8_t pad_analog_tmp[4] = {0};    // アナログ入力のデータ組み立て用
  const bool rcvd_tmp = a_ics.getKrrAllData(&krr_btn_tmp, krr_analog_tmp);
  delayMicroseconds(2);
  if (rcvd_tmp) { // リモコンデータが受信できていたら
    if (PAD_GENERALIZE) {
      pad_common_tmp = mrd_krc_buttons_common(krr_btn_tmp);
      mrd_krc_analog(krr_analog_tmp, pad_analog_tmp);
    } else {
      pad_common_tmp = krr_btn_tmp; // ボタンの変換なし生値を使用
    }
  }

  // データの組み立て(ボタン, 左スティックx, y. アナログ[2][3]は入れない)
  pre_val_tmp = uint64_t(pad_common_tmp) | (uint64_t(uint8_t(pad_analog_tmp[0])) << 16) |
                (uint64_t(uint8_t(pad_analog_tmp[1])) << 24);
  last_time_tmp = current_time_tmp; // 最後の実行時間を更新
  return pre_val_tmp;
}

//----------------------------------------------------------------------
// WIIMOTEの読み込み
//----------------------------------------------------------------------

/// @brief Wiiリモコン(とヌンチャクのC, Z)のボタンを, パッドのボタンの並びにする.
///        PAD_GENERALIZE なら PS準拠(PAD_TABLE_WIIMOTE_SOLO), そうでなければ PAD_TABLE_WIIMOTE_ORIG.
/// @param a_btn 受信したボタンの状態.
/// @return パッドのボタンのデータ.
static uint16_t mrd_wiimote_buttons(ButtonState a_btn) {
  const unsigned short *table_tmp = PAD_GENERALIZE ? PAD_TABLE_WIIMOTE_SOLO : PAD_TABLE_WIIMOTE_ORIG;
  uint16_t pad_tmp = 0;
  for (int i = 0; i < 16; i++) { // ボタン値の変換(一般化)
    if (table_tmp[i] & a_btn) {
      pad_tmp |= uint16_t(1 << i);
    }
  }
  if (a_btn & BUTTON_C) { // ヌンチャクCボタン
    pad_tmp |= PAD_GENERALIZE ? 1024 : 8192;
  }
  if (a_btn & BUTTON_Z) { // ヌンチャクZボタン
    pad_tmp |= PAD_GENERALIZE ? 2048 : 16384;
  }
  return pad_tmp;
}

/// @brief Wiiリモコンからの入力データを受信し, 処理する.
/// @return 更新されたジョイパッドの状態を64ビット整数で返す. 受信がなければ前回の値.
/// @note ESP32Wiimoteインスタンス wiimote, 定数PAD_GENERALIZE を関数内で使用.
uint64_t mrd_pad_read_wiimote() {
  static uint64_t pre_val_tmp = 0; // 前回の値を保持する静的変数
  static int calib_l1x_tmp = 0;    // ヌンチャクのスティックの中心(HOMEボタンで設定)
  static int calib_l1y_tmp = 0;

  wiimote.task(); // 受信データの問い合わせ
  if (wiimote.available() <= 0) {
    return pre_val_tmp;
  }
  const ButtonState rcvd_btn_tmp = wiimote.getButtonState();
  const NunchukState nunchuk_tmp = wiimote.getNunchukState();

  if (rcvd_btn_tmp & BUTTON_HOME) { // ホームボタンでスティックのキャリブレーション
    calib_l1x_tmp = nunchuk_tmp.xStick - 127;
    calib_l1y_tmp = nunchuk_tmp.yStick - 127;
  }

  // ヌンチャクの値を組み入れ
  // 上位バイトにx, 下位バイトにyを入れる(yが負のときにxへ繰り下がらないよう, それぞれ8bitで詰める)
  const int stick_x_tmp = constrain(nunchuk_tmp.xStick - calib_l1x_tmp - 127, -127, 127);
  const int stick_y_tmp = constrain(nunchuk_tmp.yStick - calib_l1y_tmp - 127, -127, 127);
  const uint16_t stick_tmp = uint16_t(((stick_x_tmp & 0xFF) << 8) | (stick_y_tmp & 0xFF));

  // データの組み立て(ボタン, スティック)
  pre_val_tmp = uint64_t(mrd_wiimote_buttons(rcvd_btn_tmp)) | (uint64_t(stick_tmp) << 16);
  return pre_val_tmp;
}

//==================================================================================================
//  各種パッドへの分岐
//==================================================================================================

// WIIMOTEの最新値. Core0のタスク(mrd_bt_core0_r)が書き, loop() は mrd_pad_read() で読む.
// 64ビットの値は32ビット2回で書くので, 両側でロックを使う.
static uint64_t mrd_bt_pad_val = 0;
static portMUX_TYPE mrd_bt_pad_mux = portMUX_INITIALIZER_UNLOCKED;

/// @brief このファームで使えるリモコンか. KRR5FH はR系統がICSのときだけ使える(受信機はR系統のICSの線につなぐ).
///        使えないリモコン(MERIMOTE, BLUERETRO, SBDBT, WIIMOTE_C)ではPCからのリモコンのデータをそのまま使う.
constexpr bool mrd_pad_supported(int a_pad_type) {
  return (a_pad_type == KRR5FH && MOUNT_SERVO_TYPE_R == KOICS3) || a_pad_type == WIIMOTE;
}

/// @brief 指定されたジョイパッドタイプに応じて最新データを読み取り, 64ビット整数で返す.
/// @param a_pad_type ジョイパッドのタイプ(KRR5FH, WIIMOTE. ほかは0を返す).
/// @return 64ビット整数に変換された受信データ
/// @note WIIMOTEの場合は, Core0のタスクが読んだ最新の値を返す.
uint64_t mrd_pad_read(int a_pad_type) {
  if (a_pad_type == KRR5FH && mrd_pad_supported(KRR5FH)) {
    // PAD_INTERVAL はフレーム数(config.h). mrd_pad_read_krc() にはミリ秒で渡す.
    return mrd_pad_read_krc(PAD_INTERVAL * FRAME_DURATION, ics_r);
  }
  if (a_pad_type == WIIMOTE) {
    portENTER_CRITICAL(&mrd_bt_pad_mux);
    const uint64_t val_tmp = mrd_bt_pad_val;
    portEXIT_CRITICAL(&mrd_bt_pad_mux);
    return val_tmp;
  }
  return 0;
}

//==================================================================================================
//  初期化と準備
//==================================================================================================

//----------------------------------------------------------------------
// Bluetooth, WIIMOTEの初期化
//----------------------------------------------------------------------

/// @brief Bluetoothの設定を行い, Wiiコントローラの接続を開始する. つながるか a_timeout_ms が過ぎるまで待つ.
/// @param a_mount_pad 接続するリモコンの種類(WIIMOTE のときだけ接続する).
/// @param a_timeout_ms 接続を待つ時間(ms).
/// @param a_wiimote Wiiコントローラのインスタンス.
/// @param a_led 接続待ちの間に点滅させるLEDのピン番号.
/// @param a_serial 出力先シリアルの指定.
/// @return 接続できればtrue. タイムアウト, または WIIMOTE でないときはfalse.
bool mrd_bt_wiimote_connect(int a_mount_pad,
                            int a_timeout_ms,
                            ESP32Wiimote &a_wiimote,
                            int a_led,
                            HardwareSerial &a_serial) {
  // Wiiコントローラの接続開始
  if (a_mount_pad == WIIMOTE) {
    a_serial.println("Try to connect Wiimote...");
    a_wiimote.init();
    a_wiimote.addFilter(ACTION_IGNORE, FILTER_ACCEL);

    uint16_t cnt_tmp = 0;
    unsigned long start_time_tmp = millis();
    while (!a_wiimote.available()) {

      // リモコンへの問い合わせ
      a_wiimote.task();

      // タイムアウトチェック
      if (millis() - start_time_tmp >= a_timeout_ms) {
        mrd_led_write(a_led, LOW);
        a_serial.println("Wiimote connection timed out.");
        return false;
      }

      // LEDの点滅
      cnt_tmp++;
      if (cnt_tmp < 500) {
        mrd_led_write(a_led, HIGH);
      } else {
        mrd_led_write(a_led, LOW);
      }
      if (cnt_tmp > 1000) {
        a_serial.print(".");
        cnt_tmp = 0;
      }

      delay(1); // 1ms待って再チェック
    }
    mrd_led_write(a_led, HIGH);
    a_serial.println("Wiimote successfully connected. ");
    return true;
  }
  mrd_led_write(a_led, LOW);
  return false;
}

//----------------------------------------------------------------------
// WIIMOTE用スレッド
//----------------------------------------------------------------------

/// @brief サブCPU (Core0) で実行されるBluetooth通信用のルーチン.
/// @param a_args タスクの引数(使わない).
/// @note 読んだ値は mrd_bt_pad_val に入れる(loop() は mrd_pad_read() で読む).
///       PAD_INTERVAL は使わず毎フレーム読む. wiimote.task() は1回に1パケットしか処理しないので,
///       間をあけるとBluetoothの受信キューが溢れる.
void mrd_bt_core0_r(void *a_args) { // サブCPU(Core0)で実行するプログラム
  while (true) {                    // Bluetooth待受用の無限ループ
    const uint64_t val_tmp = mrd_pad_read_wiimote();
    portENTER_CRITICAL(&mrd_bt_pad_mux);
    mrd_bt_pad_val = val_tmp;
    portEXIT_CRITICAL(&mrd_bt_pad_mux);
    vTaskDelay(pdMS_TO_TICKS(FRAME_DURATION)); // 他のタスクにCPU時間を譲る
  }
}

//------------------------------------------------------------------------------------
//  meridimへのデータ書き込み
//------------------------------------------------------------------------------------
/// @brief meridim配列にPADデータを書き込む.
/// @param a_meridim Meridim配列の共用体. 参照渡し.
/// @param a_pad_array PAD受信値の格納用配列.
/// @param a_merge PADボタンデータをマージするか. trueなら既存のデータとORをとり, falseなら上書きする.
/// @return 常にtrue.
bool mrd_meriput90_pad(Meridim90Union &a_meridim, PadUnion a_pad_array, bool a_merge) {

  // ボタンデータの処理 (マージ or 上書き)
  if (a_merge) {
    a_meridim.usval[MRD_PAD_BUTTONS] |= a_pad_array.usval[0];
  } else {
    a_meridim.usval[MRD_PAD_BUTTONS] = a_pad_array.usval[0];
  }

  // アナログ入力データの処理 (上書きのみ)
  for (int i = 1; i < 4; i++) {
    a_meridim.usval[MRD_PAD_BUTTONS + i] = a_pad_array.usval[i];
  }
  return true;
}

#endif // __MERIDIAN_BT_PAD_H__
