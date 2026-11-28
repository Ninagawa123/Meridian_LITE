#ifndef __MERIDIAN_LITE_MAIN__
#define __MERIDIAN_LITE_MAIN__

#define VER "Meridian_LITE_v1.4.0_2026_11.03" // バージョン表示

/// @file    Meridian_LITE_for_ESP32/src/main.cpp
/// @brief   Meridianはロボットのデジタルツインをスマートに実現するシステム.
/// @details Meridian Board -LITE- (ESP32DevKitC)用の Meridian_LITE.
///
/// This code is licensed under the MIT License.
/// Copyright (c) 2022 Izumi Ninagawa & Project Meridian

//==================================================================================================
//  初期設定
//==================================================================================================

// ヘッダファイルの読み込み
#include "main.h"
#include "config.h"
#include "keys.h"

#include "mrd_bt_pad.h"
#include "mrd_command.h"
#include "mrd_disp.h"
#include "mrd_eeprom.h"
#include "mrd_ether.h"
#include "mrd_gyro.h"
#include "mrd_move.h"
#include "mrd_sd.h"
#include "mrd_servo.h"
#include "mrd_util.h"
#include "mrd_wifi.h"
#include "mrd_wire0.h"

MERIDIANFLOW::Meridian mrd;

// サーボ系統ごとの半二重UARTと, その上で動くプロトコル層.
// ボードの回路は MRD_BOARD_SERVO_IF で選ぶ(0は3ステートバッファ版, 1はSN74LXC1T45版). R系統のピンも config.h で決まる.
// 送信エコーの有無は begin() で自動判定する(ECHO_AUTO).
// SN74LXC1T45版はTXとRXが同じ信号線に直結なので, 受信中はTXの出力を切る(tx_release).
// 通信速度は SERVO_BAUDRATE_L/R. 使われるのは系統の種類(MOUNT_SERVO_TYPE_L/R)のプロトコル層だけ
MrdHalfDuplexUart sv_uart_l(&Serial1, PIN_RX_L, PIN_TX_L, PIN_EN_L, MrdHalfDuplexUart::ECHO_AUTO, SERVO_TIMEOUT_L,
                            MRD_BOARD_SERVO_IF == 1);
MrdHalfDuplexUart sv_uart_r(&Serial2, PIN_RX_R, PIN_TX_R, PIN_EN_R, MrdHalfDuplexUart::ECHO_AUTO, SERVO_TIMEOUT_R,
                            MRD_BOARD_SERVO_IF == 1);
IcsHalfDuplexClass ics_l(sv_uart_l, SERVO_BAUDRATE_L);
IcsHalfDuplexClass ics_r(sv_uart_r, SERVO_BAUDRATE_R);
FeetechHalfDuplexClass ftc_l(sv_uart_l, SERVO_BAUDRATE_L);
FeetechHalfDuplexClass ftc_r(sv_uart_r, SERVO_BAUDRATE_R);
Dynamixel2HalfDuplexClass dxl2_l(sv_uart_l, SERVO_BAUDRATE_L);
Dynamixel2HalfDuplexClass dxl2_r(sv_uart_r, SERVO_BAUDRATE_R);
FutabaHalfDuplexClass ftb_l(sv_uart_l, SERVO_BAUDRATE_L);
FutabaHalfDuplexClass ftb_r(sv_uart_r, SERVO_BAUDRATE_R);
XbusHalfDuplexClass xbus_l(sv_uart_l, SERVO_BAUDRATE_L);
XbusHalfDuplexClass xbus_r(sv_uart_r, SERVO_BAUDRATE_R);
HitecHalfDuplexClass htc_l(sv_uart_l, SERVO_BAUDRATE_L);
HitecHalfDuplexClass htc_r(sv_uart_r, SERVO_BAUDRATE_R);
PmxHalfDuplexClass pmx_l(sv_uart_l, SERVO_BAUDRATE_L);
PmxHalfDuplexClass pmx_r(sv_uart_r, SERVO_BAUDRATE_R);
Dynamixel1HalfDuplexClass dxl1_l(sv_uart_l, SERVO_BAUDRATE_L);
Dynamixel1HalfDuplexClass dxl1_r(sv_uart_r, SERVO_BAUDRATE_R);

// ライブラリ導入
#include <Arduino.h>

// ハードウェアタイマーとカウンタ用変数の定義
hw_timer_t *timer = NULL;                              // ハードウェアタイマーの設定
volatile SemaphoreHandle_t timer_semaphore;            // ハードウェアタイマー用のセマフォ
portMUX_TYPE timer_mux = portMUX_INITIALIZER_UNLOCKED; // ハードウェアタイマー用のミューテックス
unsigned long cnt_frame = 0;                           // フレーム処理の完了時にカウントアップ
volatile unsigned long cnt_timer = 0;                  // フレーム用タイマーのカウントアップ

/// @brief フレーム用タイマーの割り込み. cnt_timer を保護して1増やし, セマフォで loop() に知らせる.
void IRAM_ATTR frame_timer() {
  portENTER_CRITICAL_ISR(&timer_mux);
  cnt_timer++;
  portEXIT_CRITICAL_ISR(&timer_mux);
  BaseType_t woken_tmp = pdFALSE;
  xSemaphoreGiveFromISR(timer_semaphore, &woken_tmp); // セマフォを与える
  if (woken_tmp) {
    portYIELD_FROM_ISR(); // 次のティックを待たず, 割り込みの直後に loop() へ切り替える
  }
}

/// @brief cnt_timer(割り込みで進む)を timer_mux で保護して読む.
inline unsigned long mrd_cnt_timer_read() {
  portENTER_CRITICAL(&timer_mux);
  const unsigned long cnt_tmp = cnt_timer;
  portEXIT_CRITICAL(&timer_mux);
  return cnt_tmp;
}

//==================================================================================================
//  SETUP の各段階(setup() から順に呼ぶ)
//==================================================================================================

/// @brief LED, シリアルモニター, エラーLEDのピン, コンデンサの充電待ち, 起動メッセージ.
static void mrd_setup_serial() {
  // BT接続確認用LED設定
  if (mrd_pin_led_bt() >= 0) { // ピン26をPWM等に使う場合はLEDなし
    pinMode(mrd_pin_led_bt(), OUTPUT);
  }
  mrd_led_write(mrd_pin_led_bt(), HIGH);

  // シリアルモニターの設定
  Serial.begin(SERIAL_PC_BPS);
  unsigned long start_time_tmp = millis();                             // シリアルモニターの確立待ち
  while (!Serial && (millis() - start_time_tmp < SERIAL_PC_TIMEOUT)) { // タイムアウトもチェック
    delay(1);
  }

  // ピンモードの設定
  if (mrd_pin_err_led() >= 0) { // エラー通知用LED(ピン25をPWM等に使う場合はなし)
    pinMode(mrd_pin_err_led(), OUTPUT);
  }

  // ボード搭載のコンデンサの充電時間として待機
  mrd_disp.charging(CHARGE_TIME);

  // 起動メッセージの表示(バージョン, PC-USB, SPI0, I2C0の速度)
  mrd_disp.hello_lite_esp(VER, SERIAL_PC_BPS, SPI0_SPEED, I2C0_SPEED);
}

/// @brief サーボ値の初期設定(config.h の値を反映)とゆっくり立ち上げの時間.
static void mrd_setup_servo_params() {
  // サーボ値の初期設定
  sv.m_num_max = max(mrd_used_slot_cnt(IXL_MT, IXL_MAX),  //
                     mrd_used_slot_cnt(IXR_MT, IXR_MAX)); // サーボ処理回数(使っているスロットの最大番号+1)
  for (int i = 0; i < sv.m_num_max; i++) {                // configで設定した値を反映させる
    // UARTの系統で扱うのはPWM専用(種類1/11)以外のスロット. PWM専用スロットは指令値をそのまま返す([9-1])
    sv.m_ixl_mount[i] = (IXL_MT[i] != NOSERVO && !mrd_servo_is_pwm_type(IXL_MT[i]));
    sv.m_ixr_mount[i] = (IXR_MT[i] != NOSERVO && !mrd_servo_is_pwm_type(IXR_MT[i]));
    sv.m_ixl_type[i] = IXL_MT[i];
    sv.m_ixr_type[i] = IXR_MT[i];
    sv.m_ixl_id[i] = IXL_ID[i];
    sv.m_ixr_id[i] = IXR_ID[i];
    sv.m_ixl_cw[i] = IXL_CW[i];
    sv.m_ixr_cw[i] = IXR_CW[i];
    sv.m_ixl_trim[i] = IXL_TRIM[i];
    sv.m_ixr_trim[i] = IXR_TRIM[i];
  }
  for (int i = 0; i < MRD_SERVO_SLOTS; i++) { // トルクオン時のゆっくり立ち上げの時間(mrd_servo_set_rise_ms で変えられる)
    sv.m_ixl_rise_ms[i] = MRD_SERVO_RISE_MS;
    sv.m_ixr_rise_ms[i] = MRD_SERVO_RISE_MS;
  }
}

/// @brief EEPROMの開始, config.h の値の書き込み(EEPROM_SET), サーボ設定の読み込み(EEPROM_LOAD), ダンプと確認.
static void mrd_setup_eeprom() {
  // EEPROMの開始
  Serial.print("Initializing EEPROM... ");
  Serial.println(mrd_eeprom_init(EEPROM_SIZE) ? "OK" : "Failed");

  // EEPROMにconfigのサーボ設定値を書き込む場合(起動のたびにP0-P2を書き直す. P0とP2のデータは0)
  if (EEPROM_SET) {
    Serial.println("Set EEPROM data from config.");
    Serial.println(mrd_eeprom_write(mrd_eeprom_make_data_from_cfg(sv), Serial) ? "Write EEPROM succeed."
                                                                               : "Write EEPROM failed.");
  }

  // EEPROMのP1からサーボ設定を読み込んで反映する場合. 通信で使うIDなどが決まるので, サーボの通信開始の前に行う
  if (EEPROM_LOAD) {
    mrd_eeprom_servo_stg_load(sv, false, true, Serial);
  }

  // EEPROMの内容ダンプ表示(EEPROM_DUMP)と, 各ページに印とチェックサムがあるかの表示(CHECK_EEPROM_RW)
  if (EEPROM_DUMP) {
    mrd_eeprom_dump_to_serial(EEPROM_STYLE, Serial);
  }
  if (CHECK_EEPROM_RW) {
    mrd_eeprom_ck_pages(Serial);
  }
}

/// @brief サーボUARTの通信開始と表示, SDカードの初期設定.
static void mrd_setup_servo_comm() {
  // サーボUARTの通信速度の表示
  mrd_disp.servo_bps_2lines(SERVO_BAUDRATE_L, SERVO_BAUDRATE_R);

  // サーボ用UART設定(ボードなしの単体動作ではサーボ通信をしないので開始しない)
  if (!MODE_ESP32_STANDALONE) {
    mrd_servo_begin(L, MOUNT_SERVO_TYPE_L, sv); // サーボモータの通信初期設定. Serial1
    mrd_servo_begin(R, MOUNT_SERVO_TYPE_R, sv); // サーボモータの通信初期設定. Serial2
    mrd_pwm_begin(sv);                            // PWMサーボ(本体ピン/PCA9685)の開始
  }
  mrd_disp.servo_protocol(L, MOUNT_SERVO_TYPE_L); // サーボプロトコルの表示
  mrd_disp.servo_protocol(R, MOUNT_SERVO_TYPE_R);

  // マウントされたサーボIDの表示
  mrd_disp.servo_mounts_2lines(sv);

  // SDカードの初期設定とチェック
  mrd_sd_init(MOUNT_SD, PIN_CHIPSELECT_SD);
  mrd_sd_ck(MOUNT_SD, CHECK_SD_RW);
}

/// @brief I2C0のセンサ(IMU/AHRS, INA226)の初期化とCore0のタスクの開始, ジャイロ補正の初期化.
static void mrd_setup_sensors() {
  // I2Cの初期化と開始
  bool imuahrs_mounted_tmp = mrd_wire0_setup(I2C0_SPEED, ahrs, PIN_I2C0_SDA, PIN_I2C0_SCL);

  // I2Cスレッドの開始(センサが見つかったときだけ)
  if (MOUNT_IMUAHRS == BNO055_AHRS && imuahrs_mounted_tmp) {
    xTaskCreatePinnedToCore(mrd_wire0_core0_bno055_r, "Core0_bno055_r", 4096, NULL, 2, &thp[0], 0);
    Serial.println("Core0 thread for BNO055 start.");
    delay(10);
  } else if ((mrd_imu_is_mpu(MOUNT_IMUAHRS) || MOUNT_IMUAHRS == LSM6DSV16X_IMU) &&
             imuahrs_mounted_tmp) {
    xTaskCreatePinnedToCore(mrd_wire0_core0_mpu_r, "Core0_mpu_r", 4096, NULL, 2, &thp[0], 0);
    Serial.println("Core0 thread for the IMU (MPU6050/MPU9250/LSM6DSV16X) start.");
    delay(10);
  }

  // INA226(電流・電圧センサ). IMUのタスクがあればその中で, なければ専用のタスクで読む(同じI2C0を取り合わない)
  if (MOUNT_INA226) {
    ina226.m_mounted = mrd_wire0_init_ina226();
    if (ina226.m_mounted && !(imuahrs_mounted_tmp && MOUNT_IMUAHRS != NO_IMU)) {
      xTaskCreatePinnedToCore(mrd_wire0_core0_ina226_r, "Core0_ina226_r", 4096, NULL, 2, &thp[0], 0);
      Serial.println("Core0 thread for INA226 start.");
      delay(10);
    }
  }

  // ジャイロ補正の初期化. 全スロット無効(軸0, ゲイン0)で始め, 起動シーケンスから mrd_gyro_set() で設定する
  mrd_gyro_init(sv, imuahrs_mounted_tmp);
}

/// @brief WiFiの初期化と開始(MODE_ETHER = 0).
static void mrd_setup_wifi() {
  mrd_disp.esp_wifi(WIFI_AP_SSID);
  IPAddress fixed_ip_tmp, fixed_gw_tmp, fixed_sb_tmp;
  if (MODE_FIXED_IP) { // 固定IPを使用する場合は mrd_wifi_init() で WiFi.config() に渡す
    fixed_ip_tmp = mrd_parse_ip_addr(FIXED_IP_ADDR, Serial);
    fixed_gw_tmp = mrd_parse_ip_addr(FIXED_IP_GATEWAY, Serial);
    fixed_sb_tmp = mrd_parse_ip_addr(FIXED_IP_SUBNET, Serial);
    if (!mrd_validate_network_cfg(fixed_ip_tmp, fixed_gw_tmp, fixed_sb_tmp, Serial)) { // IPのパースが失敗なら停止
      mrd_err_stop(mrd_pin_err_led(), "Please Check '#define FIXED_IP_ADDR, FIXED_IP_GATEWAY, FIXED_IP_SUBNET' in 'keys.h'", Serial);
    }
  }
  if (mrd_wifi_init(WIFI_AP_SSID, WIFI_AP_PASS, MODE_FIXED_IP, fixed_ip_tmp, fixed_gw_tmp, fixed_sb_tmp, Serial)) { // WiFiの初期化
    mrd_disp.esp_ip(MODE_FIXED_IP); // WiFiのIPの表示
  } else {
    // 止めずに続ける. loop() の mrd_wifi_keep_connected() が再接続を続け, その間はエラーLEDを点灯する
    Serial.println("ERROR: WiFi init failed (SSID/password in 'keys.h', access point, WIFI_SEND_IP). "
                   "The board keeps trying to connect; the error LED is on while WiFi is down.");
    flg.m_wifi_down = true;
    mrd_led_write(mrd_pin_err_led(), HIGH);
  }
}

/// @brief Ethernet初期化(MODE_ETHER = 1). 送信先(PC)は keys.h の ETHER_GATEWAY.
static void mrd_setup_ether() {
  byte ether_mac_tmp[6];
  if (!mrd_parse_mac_addr(ETHER_MAC, ether_mac_tmp)) {
    Serial.print("ERROR: Failed to parse MAC address ");
    Serial.println(ETHER_MAC);
    mrd_err_stop(mrd_pin_err_led(), "Please check '#define ETHER_MAC' in 'keys.h'", Serial);
  }
  if (!mrd_ether_init(PIN_CHIPSELECT_LAN, ether_mac_tmp, Serial)) {
    mrd_err_stop(mrd_pin_err_led(), "ERROR: Ethernet initialization failed. Check Ethernet hardware/config.", Serial);
  }
}

/// @brief 開始メッセージと, フレームのカウンタの初期化.
static void mrd_setup_flow_start() {
  // 開始メッセージ
  mrd_disp.flow_start_lite_esp();
  if (MODE_ESP32_STANDALONE) {
    Serial.println("CAUTION: This is ESP32 Standalone Mode. Servo communication will be ignored.");
  }

  // タイマーの初期化
  cnt_frame = 0;
  portENTER_CRITICAL(&timer_mux);
  cnt_timer = 0;
  portEXIT_CRITICAL(&timer_mux);
  tmr.m_udp_valid_ms = millis(); // UDP_FAILSAFE_MS はフローの開始から数える
}

//==================================================================================================
//  SETUP
//==================================================================================================
void setup() {
  mrd_setup_serial();
  mrd_setup_servo_params();
  mrd_setup_eeprom();
  mrd_setup_servo_comm();
  mrd_setup_sensors();
  if (!MODE_ETHER) { // MODE_ETHER = 0 ならWiFiの初期化
    mrd_setup_wifi();
  } else { // MODE_ETHER = 1 ならEthernet初期化
    mrd_setup_ether();
  }

  // コントロールパッドの種類を表示
  mrd_disp.mounted_pad(MOUNT_PAD);

  // Bluetoothの開始と表示(WIIMOTE)
  if (MOUNT_PAD == WIIMOTE) { // Bluetooth用スレッドの開始
    mrd_bt_wiimote_connect(MOUNT_PAD, PAD_INIT_TIMEOUT, wiimote, mrd_pin_led_bt(), Serial);
    xTaskCreatePinnedToCore(mrd_bt_core0_r, "Core0_BT_r", 2048, NULL, 5, &thp[2], 0);
  }

  // UDP開始用ダミーデータの生成
  s_udp_meridim.sval[MRD_MASTER] = 90;
  s_udp_meridim.sval[MRD_CKSM] = mrd.cksm_val(s_udp_meridim.sval, MRDM_LEN);
  r_udp_meridim.sval[MRD_MASTER] = 90;
  r_udp_meridim.sval[MRD_CKSM] = mrd.cksm_val(r_udp_meridim.sval, MRDM_LEN);
  memcpy(r_udp_meridim_last.bval, r_udp_meridim.bval, MRDM_BYTE);

  // タイマーの設定
  timer_semaphore = xSemaphoreCreateBinary(); // セマフォの作成
  timer = timerBegin(0, 80, true);            // タイマーの設定(1つ目のタイマーを使用, 分周比80)

  timerAttachInterrupt(timer, &frame_timer, true);     // frame_timer関数をタイマーの割り込みに登録
  timerAlarmWrite(timer, FRAME_DURATION * 1000, true); // タイマーを FRAME_DURATION(ms)ごとにトリガー
  timerAlarmEnable(timer);                             // タイマーを開始

  mrd_setup_flow_start();
}

//==================================================================================================
// MAIN LOOP の各段階(loop() から順に呼ぶ. 番号は loop() の [1]-[13])
//==================================================================================================

/// @brief 1フレームの中で, 段階をまたいで使う値(loop() の中だけで使う).
struct MrdFrameCtx {
  bool m_cksm_ok = false;      // [2-2] 受信バッファのチェックサムが正しいか
  short m_master = 0;          // [2-2] 受信した Meridim の [0]
  bool m_data_frame = false;   // [2-2] サーボの指令ではないデータ(EEPROMの内容)を運ぶフレームか, 再起動のフレームか
  bool m_seq_skip = false;     // [2-3] フレームが抜けたか
  bool m_seq_late = false;     // [2-3] 重複か遅れて届いた古いフレームか
  bool m_use_rcvd = false;     // [2-4] 受信バッファを使うか
  float m_ahrs_result[16] = {0}; // [4-1] IMU/AHRSの値
  unsigned long m_cnt_timer = 0; // [12-3] ハードウェアタイマーの値([13-1] で使う)
};

/// @brief [1] UDP送信と, MCMD_BOARD_RESTART の再起動.
static void mrd_loop_udp_send() {
  // @[1-1] UDP送信の実行
  if (flg.m_udp_send_mode) { // UDPの送信実施フラグの確認(モード確認)
    if (MODE_ETHER) {        // 1なら有線LAN通信, 0ならWiFi通信
      mrd_ether_udp_send(s_udp_meridim.bval, MRDM_BYTE);
    } else {
      mrd_wifi_udp_send(s_udp_meridim.bval, MRDM_BYTE);
    }
    flg.m_udp_rcvd = false; // UDP受信完了フラグをサゲる
  }

  // @[1-2] MCMD_BOARD_RESTART を受け付けていれば, 返信を送った後で再起動する
  if (flg.m_board_restart) {
    Serial.println("Restarting the board (MCMD_BOARD_RESTART).");
    Serial.flush();
    delay(100); // WiFi / Ethernet のドライバが返信を送り終えるのを待つ
    ESP.restart();
  }
}

/// @brief [2-1] UDPの受信待ち. パケットが届くか UDP_TIMEOUT が過ぎるまで待つ(WiFiは select() で休み, 有線LANは1msごとに確認).
static void mrd_loop_udp_recv() {
  if (flg.m_udp_recv_mode) { // UDPの受信実施フラグの確認(モード確認)
    flg.m_udp_rcvd = MODE_ETHER ? mrd_ether_udp_recv(r_udp_meridim.bval, MRDM_BYTE, UDP_TIMEOUT)
                                : mrd_wifi_udp_recv(r_udp_meridim.bval, MRDM_BYTE, UDP_TIMEOUT);
    // 起動直後はエラー表示を抑制. 表示は多くても5秒に1回(タイムアウトが続くと毎フレーム出てしまうため)
    static unsigned long timeout_shown_ms_tmp = 0;
    if (MONITOR_UDP_TIMEOUT && !flg.m_udp_rcvd && millis() > MONITOR_SUPPRESS_DURATION &&
        millis() - timeout_shown_ms_tmp >= 5000) {
      Serial.println("UDP timeout");
      timeout_shown_ms_tmp = millis();
    }
  }
}

/// @brief [2-2] チェックサムの確認と [2-3] シーケンス番号チェック. flg.m_meridim_rcvd を決める.
static void mrd_loop_frame_ck(MrdFrameCtx &a_ctx) {
  // @[2-2] チェックサムを確認
  // 今回届いてチェックサムが正しいフレームだけを受信成功とする. タイムアウトのときはバッファが前回のままなので,
  // チェックサムは正しくても新しいフレームではない. 受信を止めている(MODE_UDP_RECEIVE 0)ときはバッファの値を使う
  a_ctx.m_cksm_ok = mrd.cksm_rslt(r_udp_meridim.sval, MRDM_LEN);
  const bool fresh_tmp = flg.m_udp_recv_mode && flg.m_udp_rcvd && a_ctx.m_cksm_ok; // 今回届いた正しいフレーム
  // サーボの指令ではないデータ(EEPROMの内容)をスロットに入れて運ぶフレームと, 再起動のフレーム.
  // 最後のサーボの指令として残さず, [3-1] でスロットを最後のサーボの指令に戻す
  a_ctx.m_master = r_udp_meridim.sval[MRD_MASTER];
  a_ctx.m_data_frame = a_ctx.m_master == MCMD_EEPROM_SAVE_TRIM || a_ctx.m_master == MCMD_BOARD_RESTART ||
                     (a_ctx.m_master >= MCMD_EEPROM_PCTOBOARD_DATA0 && a_ctx.m_master < MCMD_EEPROM_PCTOBOARD_DATA0 + MRD_EEP_PAGES);
  // @[2-3] シーケンス番号チェック
  //        今回届いた正しいフレームだけを調べる(前回のままのバッファや壊れたフレームでは予想値を動かさない).
  //        予想どおりなら受け付ける. 最後に受け付けた番号と同じか少し前なら, 重複か遅れて届いた古いフレームとして
  //        受け付けない(コマンドを2回実行せず, 古い目標値も使わない). それ以外はフレームが抜けたとみなし,
  //        スキップのビットを立てて数え, 受け付けて予想値を合わせ直す.
  const int seq_rcvd_tmp = int(r_udp_meridim.usval[MRD_SEQ]);
  const int seq_expect_tmp = mrd_seq_predict_num(mrdsq.m_r_last); // シーケンス番号予想値の生成
  a_ctx.m_seq_skip = false;
  a_ctx.m_seq_late = false;
  if (fresh_tmp) {
    mrd_disp.seq_num(seq_expect_tmp, seq_rcvd_tmp, monitor.m_seq_num); // シリアルモニタ表示
    if (mrdsq.m_r_synced && seq_rcvd_tmp != seq_expect_tmp) {
      a_ctx.m_seq_late = mrd_seq_frames_behind(seq_rcvd_tmp, mrdsq.m_r_last) < MRD_SEQ_LATE_FRAMES;
      a_ctx.m_seq_skip = !a_ctx.m_seq_late;
    }
    if (!a_ctx.m_seq_late) {
      mrdsq.m_r_last = seq_rcvd_tmp;
      mrdsq.m_r_synced = true;
    }
  }
  flg.m_meridim_rcvd = fresh_tmp && !a_ctx.m_seq_late; // Meridim受信成功フラグ
}

/// @brief [2-4] 受信したフレームをUDP送信配列に転写し, [2-5] 受信のエラービットを立てる.
static void mrd_loop_frame_adopt(MrdFrameCtx &a_ctx) {
  // @[2-4] 受け付けたフレーム(受信を止めているときはバッファ)をUDP送信配列に転写する.
  //        それ以外は最後に正しく受け付けたフレームを使う. s_udp_meridim は前回の返信(サーボの現在位置や
  //        EEPROMの内容)なので, 指令には使わない
  a_ctx.m_use_rcvd = flg.m_meridim_rcvd || (!flg.m_udp_recv_mode && a_ctx.m_cksm_ok); // 受信バッファを使うか
  if (a_ctx.m_use_rcvd) {
    mrd.monitor_check_flow("CsOK", monitor.m_flow); // デバグ用フロー表示
    memcpy(s_udp_meridim.bval, r_udp_meridim.bval, MRDM_BYTE);
    if (!a_ctx.m_data_frame) {
      memcpy(r_udp_meridim_last.bval, r_udp_meridim.bval, MRDM_BYTE);
    }
  } else {
    memcpy(s_udp_meridim.bval, r_udp_meridim_last.bval, MRDM_BYTE);
  }

  // @[2-5] エラービット. 14番(PCからのUDP受信エラー)はタイムアウトかチェックサムNGで立てる. 重複や古いフレームは
  //        正しく届いているのでエラーにしない. 10番(ESP受信のスキップ検出)はフレームが抜けたときに立てる
  mrd_clear_bit16(s_udp_meridim.usval[MRD_ERR], ERRBIT_14_PC_ESP);
  mrd_clear_bit16(s_udp_meridim.usval[MRD_ERR], ERRBIT_10_UDP_ESP_SKIP);
  if (!a_ctx.m_use_rcvd && !a_ctx.m_seq_late) {
    mrd_set_bit16(s_udp_meridim.usval[MRD_ERR], ERRBIT_14_PC_ESP);
    err.m_pc_esp++;
    mrd.monitor_check_flow("CsErr*", monitor.m_flow); // デバグ用フロー表示
  }
  if (a_ctx.m_seq_skip) {
    mrd_set_bit16(s_udp_meridim.usval[MRD_ERR], ERRBIT_10_UDP_ESP_SKIP);
    err.m_esp_skip++;
  }
}

/// @brief [3-1] MasterCommand group1 の処理.
///        10101 / 10300+p のフレームは [20]-[79] がEEPROMのデータ(設定ワードとトリムなど)なので, コマンドの実行後に
///        サーボのスロットを最後のサーボの指令に戻す. 戻さないと設定ワードがコマンド, トリムが目標値として扱われる.
///        10400 のフレームも同じで, サーボの指令には使わない. 10400 を受け付けたら全サーボを脱力にしてから再起動する.
///        10101 / 10301 が書けたときは新しいトリムがRAMに反映され(いまの姿勢のまま換算), 原点(位置0)が新しいトリムの
///        位置になるので, 目標値を0にする. コマンドは直前のままで, 動きは [7-2] の移動量の制限を通る.
///        受け付けなかったフレーム(タイムアウト, 重複など)は [2-4] で最後に受け付けたフレームにしてある.
static void mrd_loop_mcmd1(const MrdFrameCtx &a_ctx) {
  const bool restore_tmp = a_ctx.m_use_rcvd && a_ctx.m_data_frame;
  const bool retrim_tmp = (a_ctx.m_master == MCMD_EEPROM_SAVE_TRIM || a_ctx.m_master == MCMD_EEPROM_PCTOBOARD_DATA0 + 1);
  const bool done_tmp = mrd_mcmd_exec_1(s_udp_meridim, flg.m_meridim_rcvd, sv, Serial);
  if (restore_tmp) {
    if (done_tmp && retrim_tmp) {
      for (int i = 0; i < MRD_SERVO_SLOTS; i++) {
        r_udp_meridim_last.sval[MRD_L_ORIGIDX + 1 + i * 2] = 0;
        r_udp_meridim_last.sval[MRD_R_ORIGIDX + 1 + i * 2] = 0;
      }
    }
    memcpy(&s_udp_meridim.sval[MRD_L_ORIGIDX], &r_udp_meridim_last.sval[MRD_L_ORIGIDX],
           sizeof(short) * (MRD_R_ORIGIDX + MRD_SERVO_SLOTS * 2 - MRD_L_ORIGIDX));
  }
  // 10400 を受け付けたら, 再起動の前のこのフレームでは全サーボを脱力にする(目標値はそのまま)
  if (flg.m_board_restart) {
    for (int i = 0; i < MRD_SERVO_SLOTS; i++) {
      s_udp_meridim.sval[MRD_L_ORIGIDX + i * 2] = 0;
      s_udp_meridim.sval[MRD_R_ORIGIDX + i * 2] = 0;
    }
  }
}

/// @brief [3-2] フェイルセーフ. 正しいフレームが UDP_FAILSAFE_MS 届かなければ, 全サーボのスロットのコマンドを0(脱力)にする.
///        次に正しいフレームを受け付けたら元に戻る. [3-1] でスロットを戻した後に行う.
static void mrd_loop_failsafe() {
  if (flg.m_meridim_rcvd) {
    tmr.m_udp_valid_ms = millis();
  }
  if (UDP_FAILSAFE_MS > 0 && flg.m_udp_recv_mode) {
    const bool lost_tmp = (millis() - tmr.m_udp_valid_ms >= (unsigned long)UDP_FAILSAFE_MS);
    if (lost_tmp != flg.m_udp_failsafe) {
      flg.m_udp_failsafe = lost_tmp;
      if (lost_tmp) {
        Serial.printf("UDP failsafe: no valid frame for %d ms, all servos torque off.\n", int(UDP_FAILSAFE_MS));
      } else {
        Serial.println("UDP failsafe: valid frames again, normal operation.");
      }
    }
    if (lost_tmp) {
      mrd_servo_all_off(s_udp_meridim, false);
    }
  }
}

/// @brief [4] センサー類読み取り.
static void mrd_loop_sensors(MrdFrameCtx &a_ctx) {
  // @[4-1] センサ値のMeridimへの転記(Core0のタスクが読み終えた最新の1組を取り出す)
  uint32_t ahrs_cnt_tmp = 0;
  mrd_wire0_take_result(ahrs, a_ctx.m_ahrs_result, &ahrs_cnt_tmp);
  mrd_meriput90_ahrs(s_udp_meridim, a_ctx.m_ahrs_result, MOUNT_IMUAHRS);
  mrd_meriput90_ina226(s_udp_meridim); // MOUNT_INA226: [86] 電圧(V×100), [87] 電流(mA)

  // @[4-2] IMU/AHRSの値が止まっていないか(止まっていればジャイロ補正を止め, エラーLEDを点灯する)
  mrd_gyro_stale_update(ahrs_cnt_tmp, millis(), Serial);
}

/// @brief [5] リモコンの読み取り.
static void mrd_loop_pad() {
  // @[5-1] リモコンデータの書き込み(このファームで使えるリモコンのときだけ. ほかはPCからのデータのまま)
  if (mrd_pad_supported(MOUNT_PAD)) {
    pad_array.ui64val = mrd_pad_read(MOUNT_PAD);                   // リモコンデータの読み込み
    mrd_meriput90_pad(s_udp_meridim, pad_array, PAD_BUTTON_MERGE); // リモコンの値をmeridimに格納する
  }
  if (monitor.m_pad) { // ボタンとスティックの値を表示(MONITOR_PAD)
    Serial.printf("pad: %u %d %d %d\n", s_udp_meridim.usval[MRD_PAD_BUTTONS], s_udp_meridim.sval[MRD_PAD_BUTTONS + 1],
                  s_udp_meridim.sval[MRD_PAD_BUTTONS + 2], s_udp_meridim.sval[MRD_PAD_BUTTONS + 3]);
  }
}

/// @brief [7-2] の1スロット分. 受信した目標値を, 起動直後の待ち, ゆっくり立ち上げ, 移動量の制限を通してサーボ配列に書く.
///        起動直後は実角度を読めるまで, トルクオンの指令でも脱力で送る. 読めないサーボは MRD_SERVO_READ_WAIT_FRAMES
///        まで待ち, 戻り値のないサーボ(PWM, XBUS)は待たない.
///        脱力からトルクオンにしたときは, その時の実角度から目標値まで m_rise_ms かけてなめらかに動く.
///        1フレームの変化量はいつも SERVO_STEP_MAX[degree] まで. 基準は前回の指令値(トルクオン直後は実角度).
///        m_tgt_past(前回の値)はサーボから読んだ実角度. 戻り値のないサーボ(PWMなど)は前回の指令値(起動直後は0).
/// @param a_ln 系統のスロットの配列.
/// @param a_ix スロット番号.
/// @param a_now_ms このフレームの時刻(ms).
static void mrd_loop_tgt_slot(const MrdSvLine &a_ln, int a_ix, unsigned long a_now_ms) {
  short &cmd_tmp = s_udp_meridim.sval[a_ln.m_orig + a_ix * 2];
  const float val_tmp = s_udp_meridim.sval[a_ln.m_orig + 1 + a_ix * 2] * 0.01f;   // 受信したdegree
  a_ln.m_tgt_past[a_ix] = a_ln.m_tgt[a_ix];                                       // 前回のdegreeをキープ
  if (!a_ln.m_base_ok[a_ix]) { // 起動直後は実角度を読めたら動き出す(読めないサーボは待つ上限まで)
    const bool no_reply_tmp = MODE_ESP32_STANDALONE || mrd_servo_is_pwm_type(a_ln.m_mt[a_ix]) || a_ln.m_line_type == JRXBUS;
    a_ln.m_base_ok[a_ix] = a_ln.m_angle_read[a_ix] || no_reply_tmp || cnt_frame >= MRD_SERVO_READ_WAIT_FRAMES;
    if (!a_ln.m_base_ok[a_ix]) {
      cmd_tmp = 0; // 脱力で送って実角度を読む([8])
    }
  }
  const bool on_tmp = mrd_servo_cmd_is_on(cmd_tmp);
  if (on_tmp && !a_ln.m_on_past[a_ix]) { // 脱力からトルクオンにした. いまの実角度から立ち上げを始める
    a_ln.m_rise_t0[a_ix] = a_now_ms;
    a_ln.m_rise_from[a_ix] = a_ln.m_tgt_past[a_ix];
    a_ln.m_cmd_past[a_ix] = a_ln.m_tgt_past[a_ix];
  }
  a_ln.m_on_past[a_ix] = on_tmp;
  if (on_tmp) { // トルクオン. 立ち上げ中の目標値へ, 前回の指令値から SERVO_STEP_MAX 以内で近づける
    const float goal_tmp =
        mrd_rise_tgt(val_tmp, a_ln.m_rise_from[a_ix], a_now_ms - a_ln.m_rise_t0[a_ix], a_ln.m_rise_ms[a_ix]);
    a_ln.m_tgt[a_ix] = mrd_step_limit(goal_tmp, a_ln.m_cmd_past[a_ix], SERVO_STEP_MAX);
  } else { // 脱力中はサーボは動かない. 返信の値は [8] で読んだ実角度(戻り値のないサーボはこの値)
    a_ln.m_tgt[a_ix] = mrd_step_limit(val_tmp, a_ln.m_tgt_past[a_ix], SERVO_STEP_MAX);
  }
  a_ln.m_cmd_past[a_ix] = a_ln.m_tgt[a_ix]; // 今回の指令値を次回の基準としてキープ
}

/// @brief [7] ESP32内部で位置制御する場合の処理.
static void mrd_loop_targets(const MrdFrameCtx &a_ctx) {
  // @[7-1] ESP32による目標値の計算
  // 以下はリモコンの左十字キー左右でL系統0番サーボ(首部)を30度左右にふるサンプル.
  // 受信した目標値(100倍値)を書き換えるので, [7-2] のゆっくり立ち上げと移動量の制限を通る
  if (s_udp_meridim.sval[MRD_PAD_BUTTONS] == PAD_RIGHT) {
    s_udp_meridim.sval[MRD_L_ORIGIDX + 1] = -3000; // -30度
  } else if (s_udp_meridim.sval[MRD_PAD_BUTTONS] == PAD_LEFT) {
    s_udp_meridim.sval[MRD_L_ORIGIDX + 1] = 3000; // +30度
  }

  // @[7-2] 目標値をサーボ配列に書き込む(L系統, R系統の順. mrd_loop_tgt_slot)
  const unsigned long now_ms_tmp = millis();
  for (UartLine line_tmp : {L, R}) {
    const MrdSvLine ln_tmp = mrd_sv_line(sv, line_tmp);
    for (int i = 0; i < sv.m_num_max; i++) {
      mrd_loop_tgt_slot(ln_tmp, i, now_ms_tmp);
    }
  }

  // @[7-3] ジャイロ補正. トルクオンのスロットの目標値に ゲイン × 角速度 を足す(mrd_gyro.h).
  //        前回の指令値(m_cmd_past)は補正の前の値なので, 補正は積み上がらない
  mrd_gyro_apply(sv, s_udp_meridim, a_ctx.m_ahrs_result);
}

/// @brief [8] サーボ動作の実行.
static void mrd_loop_servo_drive() {
  // @[8-1] サーボ受信値の処理
  if (!MODE_ESP32_STANDALONE) {                                                      // サーボ処理を行うかどうか
    mrd_servo_drive_lite(s_udp_meridim, MOUNT_SERVO_TYPE_L, MOUNT_SERVO_TYPE_R, sv); // サーボ動作を実行する
  } else {
    // ボード単体動作モードの場合はサーボ処理をせずL0番サーボ値として+-30度のサインカーブ値を返す
    tmr.m_cnt_loop += tmr.m_cnt_loop_dlt; // サイン計算用の循環カウンタを進める
    if (tmr.m_cnt_loop > tmr.m_cnt_loop_max) {
      tmr.m_cnt_loop = 0;
    }
    sv.m_ixl_tgt[0] = sin(tmr.m_cnt_loop * M_PI / 180.0) * 30;
  }
}

/// @brief [9-1] サーボIDごとの現在位置か計算結果を配列に格納.
///        PWM専用スロット(種類1/11)と戻り値のないサーボ(PWM, XBUS, 動作中のHitec)は指令値を返す.
///        マウントしていないスロットは, SERVO_UNMOUNT_REPLY が0ならコマンド・角度とも0を返し, 1なら受信した値をそのまま返す.
///        ボード単体動作モードでは, L系統0番はサーボの設定がなくてもマウントしているとみなし, [8-1] のサインカーブを返す.
static void mrd_loop_servo_reply() {
  for (UartLine line_tmp : {L, R}) { // 各スロットは自分の2語だけを書くので, L/Rの順は関係ない
    const MrdSvLine ln = mrd_sv_line(sv, line_tmp);
    for (int i = 0; i < MRD_SERVO_SLOTS; i++) {
      const bool standalone_sine_tmp = (MODE_ESP32_STANDALONE && line_tmp == L && i == 0);
      mrd_servo_slot_reply(s_udp_meridim, ln.m_orig, i, ln.m_mt[i],
                           standalone_sine_tmp || (ln.m_line_type != NOSERVO && i < sv.m_num_max && ln.m_mount[i]), &ln.m_tgt[i]);
    }
  }
}

/// @brief [12-3] フレームの遅れを検出する. 処理の終わりでタイマーがすでに次のフレームの時刻を過ぎていれば遅れ.
///        遅れたら返信のエラービット11番を立て, エラーLED(PIN_ERR_LED)を点灯する.
///        エラーLEDは WiFi が切れている間と, IMU/AHRSの値が止まっている間も点灯する.
static void mrd_loop_frame_delay_led(MrdFrameCtx &a_ctx) {
  cnt_frame++;
  a_ctx.m_cnt_timer = mrd_cnt_timer_read(); // ハードウェアタイマーの値を読む
  flg.m_frame_delay = (a_ctx.m_cnt_timer >= cnt_frame);
  if (flg.m_frame_delay) {
    mrd_set_bit16(s_udp_meridim.usval[MRD_ERR], ERRBIT_11_BOARD_DELAY);
    if (MONITOR_FRAME_DELAY) {
      Serial.printf("Frame delay: %lu frame(s) behind.\n", a_ctx.m_cnt_timer - cnt_frame + 1);
    }
  } else {
    mrd_clear_bit16(s_udp_meridim.usval[MRD_ERR], ERRBIT_11_BOARD_DELAY);
  }
  if (!MODE_ETHER) {
    flg.m_wifi_down = !mrd_wifi_keep_connected(Serial); // WiFi.reconnect() は数秒に1回まで
  }
  mrd_led_write(mrd_pin_err_led(), (flg.m_frame_delay || flg.m_wifi_down || flg.m_imu_stale) ? HIGH : LOW);
}

/// @brief [12] UDP送信信号作成.
static void mrd_loop_reply_finish(MrdFrameCtx &a_ctx) {
  // @[12-1] フレームスキップ検出用のカウントをカウントアップして送信用に格納
  mrdsq.m_s_inc = mrd.seq_increase_num(mrdsq.m_s_inc);
  s_udp_meridim.usval[MRD_SEQ] = mrdsq.m_s_inc;

  // @[12-2] エラーが出たサーボのインデックス番号を格納
  s_udp_meridim.ubval[MRD_ERR_l] = mrd_servo_errcode_make_lite(sv);
  mrd_disp.servo_err(s_udp_meridim.ubval[MRD_ERR_l], monitor.m_servo_err); // 変わったら表示(MONITOR_ERR_SERVO)

  // @[12-3] フレームの遅れの検出とエラーLED
  mrd_loop_frame_delay_led(a_ctx);

  // @[12-4] チェックサムを計算して格納
  mrd_meriput90_cksm(s_udp_meridim);
}

/// @brief [13] フレーム終端処理.
static void mrd_loop_frame_wait(MrdFrameCtx &a_ctx) {
  // @[13-1] count_timerがcount_frameに追いつくまで待機
  //         タイマー割り込みがセマフォを与えるまで休む. 空回りしないので発熱せず, アイドルタスクも動く.
  //         遅れたフレームは待たない(タイマーが先に進んでいる)ので, 遅れは次のフレームで取り戻す
  while (a_ctx.m_cnt_timer < cnt_frame) {
    xSemaphoreTake(timer_semaphore, portMAX_DELAY);
    a_ctx.m_cnt_timer = mrd_cnt_timer_read();
  }

  // @[13-2] 必要に応じてフレームの遅れの累積をリセット(cnt_frame をタイマーに合わせる)
  if (flg.m_cnt_frame_reset) {
    portENTER_CRITICAL(&timer_mux);
    cnt_frame = cnt_timer;
    portEXIT_CRITICAL(&timer_mux);
    flg.m_cnt_frame_reset = false; // リセットは1回だけ(残すと毎フレームリセットされ遅れの追い付きが効かない)
  }
}

//==================================================================================================
// MAIN LOOP
//==================================================================================================
void loop() {
  MrdFrameCtx ctx_tmp;

  mrd.monitor_check_flow("[1]", monitor.m_flow); // [1] UDP送信
  mrd_loop_udp_send();

  mrd.monitor_check_flow("[2]", monitor.m_flow); // [2] UDP受信
  mrd_loop_udp_recv();
  mrd_loop_frame_ck(ctx_tmp);
  mrd_loop_frame_adopt(ctx_tmp);

  mrd.monitor_check_flow("[3]", monitor.m_flow); // [3] MasterCommand group1 の処理とフェイルセーフ
  mrd_loop_mcmd1(ctx_tmp);
  mrd_loop_failsafe();

  mrd.monitor_check_flow("[4]", monitor.m_flow); // [4] センサー類読み取り
  mrd_loop_sensors(ctx_tmp);

  mrd.monitor_check_flow("[5]", monitor.m_flow); // [5] リモコンの読み取り
  mrd_loop_pad();

  mrd.monitor_check_flow("[6]", monitor.m_flow); // [6] MasterCommand group2 の処理
  mrd_mcmd_exec_2(s_udp_meridim, flg.m_meridim_rcvd, sv, Serial);

  mrd.monitor_check_flow("[7]", monitor.m_flow); // [7] ESP32内部で位置制御する場合の処理
  mrd_loop_targets(ctx_tmp);

  mrd.monitor_check_flow("[8]", monitor.m_flow); // [8] サーボ動作の実行
  mrd_loop_servo_drive();

  mrd.monitor_check_flow("[9]", monitor.m_flow); // [9] サーボ受信値の処理
  mrd_loop_servo_reply();

  mrd.monitor_check_flow("[10]", monitor.m_flow); // [10] エラーリポートの表示
  mrd_disp.all_err(MONITOR_ERR_ALL, err);

  mrd.monitor_check_flow("[11]", monitor.m_flow); // [11] MasterCommand group3 の処理
  mrd_mcmd_exec_3(s_udp_meridim, flg.m_meridim_rcvd, sv, Serial);

  mrd.monitor_check_flow("[12]", monitor.m_flow); // [12] UDP送信信号作成
  mrd_loop_reply_finish(ctx_tmp);

  mrd.monitor_check_flow("[13]", monitor.m_flow); // [13] フレーム終端処理
  mrd_loop_frame_wait(ctx_tmp);

  mrd.monitor_check_flow("\n", monitor.m_flow); // 動作チェック用シリアル表示
}

#endif // __MERIDIAN_LITE_MAIN__
