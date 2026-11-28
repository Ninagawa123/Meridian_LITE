#ifndef __MERIDIAN_COMMAND_H__
#define __MERIDIAN_COMMAND_H__

// ヘッダファイルの読み込み
#include "config.h"
#include "main.h"

// ライブラリ導入
#include "mrd_eeprom.h"
#include "mrd_servo.h"

//==================================================================================================
//  コマンド処理
//==================================================================================================
// Meridimの[0]が1-999ならMeridimの長さ(通常のフレーム. 既定は90). それ以外はコマンド.
// フレームの中の3か所(第1群: [3], 第2群: [6], 第3群: [11])で, それぞれの群のコマンドを実行する.

// 第1群の各コマンドの処理(mrd_mcmd_exec_1 から呼ぶ. 説明は各関数の @brief)

/// @brief MCMD_ERR_CLEAR_SERVO_ID (10004) 通信エラーサーボIDのクリア.
///        エラーの数とサーボの状態(つながっていない印)を消す. まだつながっていなければ, また数え直して印が付く
static bool mrd_cmd1_err_clear_servo_id(ServoParam &a_sv, HardwareSerial &a_serial) {
  for (int i = 0; i < MRD_SERVO_SLOTS; i++) {
    a_sv.m_ixl_err[i] = 0;
    a_sv.m_ixr_err[i] = 0;
    a_sv.m_ixl_stat[i] = 0;
    a_sv.m_ixr_stat[i] = 0;
  }
  a_serial.printf("cmd: reset servo error id.[%d]\n", MCMD_ERR_CLEAR_SERVO_ID);
  return true;
}

/// @brief MCMD_EEPROM_PCTOBOARD_DATA0 + p (10300-10315) 受信した[2]-[87]をEEPROMのページpに書く.
///        返信の[0]は, 書けたら 10300+p のまま, 書けなければ MCMD_NAK.
///        P1(サーボのスロット)はトリムと回転方向をすぐ反映する(いまの姿勢を保つ. マウントとIDは再起動後).
///        フレームのサーボのスロットは main.cpp [3-1] で最後のサーボの指令に戻し, 目標値を原点(新しいトリムの位置)にする
static bool mrd_cmd1_eeprom_write_page(int a_page, Meridim90Union &a_meridim, ServoParam &a_sv,
                                       HardwareSerial &a_serial) {
  const short master_tmp = a_meridim.sval[MRD_MASTER];
  flg.m_cnt_frame_reset = true; // 書き込みは1フレームより長くかかることがある
  if (!mrd_eeprom_write_page(a_page, a_meridim.sval, a_serial)) {
    a_serial.printf("cmd: write EEPROM page P%d failed.[%d]\n", a_page, master_tmp);
    a_meridim.sval[MRD_MASTER] = MCMD_NAK;
    return false;
  }
  a_serial.printf("cmd: write EEPROM page P%d succeed.[%d]\n", a_page, master_tmp);
  if (a_page == 1) {
    mrd_eeprom_servo_trims_apply(a_sv, a_meridim.sval); // フレームの[2]-[87]はP1と同じ並び
  }
  return true;
}

/// @brief MCMD_BOARD_RESTART (10400) ボードを再起動する. 受信したフレームの全サーボのスロットのコマンドが0の
///        ときだけ受け付け, 返信([0]は MCMD_ACK)を送った後で再起動する(main.cpp [1-2]).
///        受け付けないときは返信の[0]が10400のまま(コンソールは「再起動しなかった」と表示する)
static bool mrd_cmd1_board_restart(Meridim90Union &a_meridim, HardwareSerial &a_serial) {
  for (int i = 0; i < MRD_SERVO_SLOTS; i++) {
    if (a_meridim.sval[MRD_L_ORIGIDX + i * 2] != 0 || a_meridim.sval[MRD_R_ORIGIDX + i * 2] != 0) {
      a_serial.printf("cmd: restart refused: the commands of all servo slots must be 0.[%d]\n", MCMD_BOARD_RESTART);
      return false;
    }
  }
  a_serial.printf("cmd: restart the board after the reply.[%d]\n", MCMD_BOARD_RESTART);
  a_meridim.sval[MRD_MASTER] = MCMD_ACK;
  flg.m_board_restart = true;
  return true;
}

/// @brief MCMD_EEPROM_SAVE_TRIM (10101) 受信したサーボの設定ワードとトリムをEEPROMのP1に書く.
///        書けなければ返信の[0]を MCMD_NAK にする. 書けたら設定をすぐ反映する(10102 や再起動を待たずに使う).
///        フレームのサーボのスロットは main.cpp [3-1] で最後のサーボの指令に戻し, 目標値を原点(新しいトリムの位置)にする
static bool mrd_cmd1_eeprom_save_trim(Meridim90Union &a_meridim, ServoParam &a_sv, HardwareSerial &a_serial) {
  a_serial.printf("cmd: set EEPROM data from current trim.[%d]\n", MCMD_EEPROM_SAVE_TRIM);
  flg.m_cnt_frame_reset = true; // 書き込みは1フレームより長くかかることがある

  // いまのP1を土台にする(使っていないスロットと, サーボのスロット以外の語を消さないため).
  // P1に印とチェックサムがなければ(未書き込み, 消去状態, 壊れている)土台は0にする(docs/EEPROM_LAYOUT.md)
  int16_t words_tmp[MRD_EEP_PAGE_WORDS] = {0};
  if (!mrd_eeprom_read_page(1, words_tmp) || !mrd_eeprom_page_valid(1, words_tmp)) {
    memset(words_tmp, 0, sizeof(words_tmp));
  }
  // 使っているスロットの設定ワードとトリム(P1の並び: L系統は[20+i*2]と[21+i*2], R系統は[50]から)
  for (int i = 0; i < a_sv.m_num_max; i++) {
    for (int k = 0; k < 2; k++) {
      words_tmp[MRD_L_ORIGIDX + i * 2 + k] = a_meridim.sval[MRD_L_ORIGIDX + i * 2 + k];
      words_tmp[MRD_R_ORIGIDX + i * 2 + k] = a_meridim.sval[MRD_R_ORIGIDX + i * 2 + k];
    }
  }
  if (!mrd_eeprom_write_page(1, words_tmp, a_serial)) {
    a_serial.println("write EEPROM failed.");
    a_meridim.sval[MRD_MASTER] = MCMD_NAK;
    return false;
  }
  a_serial.println("write EEPROM succeed.");
  mrd_eeprom_servo_stg_apply(a_sv, words_tmp, true); // いまの姿勢を保つ
  return true;
}

/// @brief Master Commandの第1群を実行する(受信直後, サーボの目標値を作る前).
/// @param a_meridim 実行したいコマンドの入ったMeridim配列(参照渡し).
/// @param a_rcvd Meridimを正しく受信できたか.
/// @param a_sv サーボパラメータの構造体(参照渡し).
/// @param a_serial 表示に使うシリアル.
/// @return コマンドを実行した場合はtrue, しなかった(または失敗した)場合はfalseを返す.
bool mrd_mcmd_exec_1(Meridim90Union &a_meridim, bool a_rcvd, ServoParam &a_sv, HardwareSerial &a_serial) {
  if (!a_rcvd) {
    return false;
  }
  const short master_tmp = a_meridim.sval[MRD_MASTER];

  if (master_tmp == MCMD_ERR_CLEAR_SERVO_ID) {
    return mrd_cmd1_err_clear_servo_id(a_sv, a_serial);
  }

  // コマンド:MCMD_BOARD_TRANSMIT_ACTIVE (10005) UDP受信の通信周期制御をボード側主導に(デフォルト)
  // LITEはボード主導の周期だけなので, フレームの管理時計をリセットするだけ
  if (master_tmp == MCMD_BOARD_TRANSMIT_ACTIVE) {
    flg.m_cnt_frame_reset = true; // フレームの管理時計のリセットフラグをセット
    a_serial.printf("cmd: board-led cycle (the only mode of LITE).[%d]\n", MCMD_BOARD_TRANSMIT_ACTIVE);
    return true;
  }

  const int write_page_tmp = master_tmp - MCMD_EEPROM_PCTOBOARD_DATA0;
  if (write_page_tmp >= 0 && write_page_tmp < MRD_EEP_PAGES) {
    return mrd_cmd1_eeprom_write_page(write_page_tmp, a_meridim, a_sv, a_serial);
  }

  if (master_tmp == MCMD_BOARD_RESTART) {
    return mrd_cmd1_board_restart(a_meridim, a_serial);
  }

  // コマンド:MCMD_EEPROM_ENTER_WRITE (10009) EEPROMの書き込みモードスタート
  // LITEはページを直接書く(10300+p)ので, フレームの管理時計をリセットするだけ
  if (master_tmp == MCMD_EEPROM_ENTER_WRITE) {
    flg.m_cnt_frame_reset = true; // フレームの管理時計のリセットフラグをセット
    return true;
  }

  if (master_tmp == MCMD_EEPROM_SAVE_TRIM) {
    return mrd_cmd1_eeprom_save_trim(a_meridim, a_sv, a_serial);
  }

  // コマンド:MCMD_EEPROM_LOAD_TRIM (10102) EEPROMのP1からサーボの設定(トリムなど)を読み込んで設定
  // いまの姿勢は保つ. 新しいトリムの位置へは, PCからの目標値で(SERVO_STEP_MAX の制限のもとで)動く
  if (master_tmp == MCMD_EEPROM_LOAD_TRIM) {
    mrd_eeprom_servo_stg_load(a_sv, true, true, a_serial);
    return true;
  }
  return false;
}

// 第2群の各コマンドの処理(mrd_mcmd_exec_2 から呼ぶ. 説明は各関数の @brief)

/// @brief MCMD_SENSOR_ALL_CALIB(10003) IMU/AHRSのロール・ピッチ・ヨーを現在値を原点としてリセット.
static bool mrd_cmd2_sensor_all_calib(HardwareSerial &a_serial) {
  portENTER_CRITICAL(&ahrs_mux); // Core0 のセンサのタスクと同じ組の値を使う
  ahrs.m_roll_origin = ahrs.m_roll_source;
  ahrs.m_pitch_origin = ahrs.m_pitch_source;
  ahrs.m_yaw_origin = ahrs.m_yaw_source;
  portEXIT_CRITICAL(&ahrs_mux);
  a_serial.printf("cmd: calibrate sensor's roll, pitch and yaw.[%d]\n", MCMD_SENSOR_ALL_CALIB);
  return true;
}

/// @brief MCMD_BOARD_STOP_DURING (10008) ボードの処理を meridim[MRD_STOP_MS_IDX] ミリ秒だけ止める.
static bool mrd_cmd2_board_stop_during(const Meridim90Union &a_meridim, HardwareSerial &a_serial) {
  const int stop_ms_tmp = a_meridim.sval[MRD_STOP_MS_IDX];
  a_serial.printf("cmd: stop ESP32's processing during %d ms.[%d]\n", stop_ms_tmp, MCMD_BOARD_STOP_DURING);
  if (stop_ms_tmp > 0) {
    delay(stop_ms_tmp);
  }
  flg.m_cnt_frame_reset = true; // フレームの管理時計のリセットフラグをセット
  return true;
}

/// @brief Master Commandの第2群を実行する(センサとリモコンを読んだ後, サーボの目標値を作る前).
/// @param a_meridim 実行したいコマンドの入ったMeridim配列(参照渡し).
/// @param a_rcvd Meridimを正しく受信できたか.
/// @param a_sv サーボパラメータの構造体(参照渡し. 今は使わない).
/// @param a_serial 表示に使うシリアル.
/// @return コマンドを実行した場合はtrue, しなかった場合はfalseを返す.
bool mrd_mcmd_exec_2(Meridim90Union &a_meridim, bool a_rcvd, ServoParam &a_sv, HardwareSerial &a_serial) {
  (void)a_sv;
  if (!a_rcvd) {
    return false;
  }
  const short master_tmp = a_meridim.sval[MRD_MASTER];

  // コマンド:[0] 全サーボ脱力(毎フレーム届くので表示はしない)
  if (master_tmp == MCMD_TORQUE_ALL_OFF) {
    mrd_servo_all_off(a_meridim, false);
    return true;
  }

  // コマンド:MCMD_SENSOR_YAW_CALIB(10002) IMU/AHRSのヨー軸リセット
  if (master_tmp == MCMD_SENSOR_YAW_CALIB) {
    portENTER_CRITICAL(&ahrs_mux);
    ahrs.m_yaw_origin = ahrs.m_yaw_source;
    portEXIT_CRITICAL(&ahrs_mux);
    a_serial.printf("cmd: calibrate sensor's yaw.[%d]\n", MCMD_SENSOR_YAW_CALIB);
    return true;
  }

  if (master_tmp == MCMD_SENSOR_ALL_CALIB) {
    return mrd_cmd2_sensor_all_calib(a_serial);
  }

  // コマンド:MCMD_BOARD_TRANSMIT_PASSIVE (10006) UDP受信の通信周期制御をPC側主導に(SSH的な動作)
  // LITEでは未対応. ボード主導の周期のままで, フレームの管理時計をリセットするだけ
  if (master_tmp == MCMD_BOARD_TRANSMIT_PASSIVE) {
    flg.m_cnt_frame_reset = true; // フレームの管理時計のリセットフラグをセット
    a_serial.printf("cmd: passive mode is not supported by LITE; keep the board-led cycle.[%d]\n",
                    MCMD_BOARD_TRANSMIT_PASSIVE);
    return true;
  }

  // コマンド:MCMD_FRAMETIMER_RESET (10007) フレームカウンタを現在時刻にリセット
  if (master_tmp == MCMD_FRAMETIMER_RESET) {
    flg.m_cnt_frame_reset = true; // フレームの管理時計のリセットフラグをセット
    return true;
  }

  if (master_tmp == MCMD_BOARD_STOP_DURING) {
    return mrd_cmd2_board_stop_during(a_meridim, a_serial);
  }
  return false;
}

/// @brief Master Commandの第3群を実行する(サーボを動かして返信を作った後). 返信の内容を書き換えるコマンド.
/// @param a_meridim 実行したいコマンドの入ったMeridim配列(参照渡し).
/// @param a_rcvd Meridimを正しく受信できたか.
/// @param a_sv サーボパラメータの構造体(参照渡し).
/// @param a_serial 表示に使うシリアル.
/// @return コマンドを実行した場合はtrue, しなかった場合はfalseを返す.
bool mrd_mcmd_exec_3(Meridim90Union &a_meridim, bool a_rcvd, ServoParam &a_sv, HardwareSerial &a_serial) {
  if (!a_rcvd) {
    return false;
  }
  const short master_tmp = a_meridim.sval[MRD_MASTER];

  // コマンド:MCMD_START_TRIM_SETTING (10100) TRIM設定のスタート(Meridian_console連携)
  // EEPROMのP1(トリムと回転方向など)をRAMに読み込み, いまの姿勢のまま新しいトリムに換算する.
  // サーボは, PCが送る目標値(位置0 = トリムの位置)へ SERVO_STEP_MAX の制限のもとで動く. P1をPCに返す
  if (master_tmp == MCMD_START_TRIM_SETTING) {
    mrd_eeprom_servo_stg_load(a_sv, true, true, a_serial);
    mrd_eeprom_page_to_meridim(1, a_meridim); // P1の[2]-[87]. [0]は10201
    a_serial.printf("cmd: enter trim setting mode and send EEPROM[1][*] to PC.[%d]\n", MCMD_START_TRIM_SETTING);
    return true;
  }

  // コマンド:MCMD_EEPROM_BOARDTOPC_DATA0 + p (10200-10215) EEPROMのページpの[2]-[87]をボードからPCにMeridimで送信する
  // EEPROM_SIZE に収まらないページは MCMD_NAK を返す
  const int read_page_tmp = master_tmp - MCMD_EEPROM_BOARDTOPC_DATA0;
  if (read_page_tmp >= 0 && read_page_tmp < MRD_EEP_PAGES) {
    if (!mrd_eeprom_page_to_meridim(read_page_tmp, a_meridim)) {
      a_meridim.sval[MRD_MASTER] = MCMD_NAK;
      a_serial.printf("cmd: EEPROM page P%d is out of EEPROM_SIZE.[%d]\n", read_page_tmp, master_tmp);
      return false;
    }
    a_serial.printf("cmd: send EEPROM page P%d to PC.[%d]\n", read_page_tmp, master_tmp);
    return true;
  }

  return false;
}

#endif // __MERIDIAN_COMMAND_H__
