#ifndef __MERIDIAN_SERVO_DISTRIBUTOR_H__
#define __MERIDIAN_SERVO_DISTRIBUTOR_H__

// ヘッダファイルの読み込み
#include "config.h"
#include "main.h"
#include "mrd_module/sv_base.h" // サーボ通信の土台と共通部品(sv_*.h も使う)

/// @brief 次のフレームで現在位置を読まないか(読まないと前回の値を返す). mrd_servo_drive_lite() で使い, 使ったら戻す.
///        このファームでは使わない. ステッパーの skip_reads() を試すときに true にする.
static bool mrd_servo_skip_reads_frame = false;

// 各プロトコル層の読み込み(sv_base.h より後に置く)
// 各プロトコル層は sv_base.h を自分で読み込むので, 並び順は問わない
#include "mrd_module/sv_dxl1.h"
#include "mrd_module/sv_dxl2.h"
#include "mrd_module/sv_ftbrx.h"
#include "mrd_module/sv_ftc.h"
#include "mrd_module/sv_hitec.h"
#include "mrd_module/sv_ics.h"
#include "mrd_module/sv_pmx.h"
#include "mrd_module/sv_pwm.h"
#include "mrd_module/sv_xbus.h"

/// @brief 2つの値の大きい方(コンパイル時定数用).
constexpr size_t mrd_size_max(size_t a_a, size_t a_b) { return a_a > a_b ? a_a : a_b; }

/// @brief 1系統分のステッパーを置く領域の大きさ(byte). 全プロトコルのステッパーのうち最大のもの.
///        プロトコルを追加したら, ここにそのステッパーを加える.
constexpr size_t MRD_STEPPER_BUF_BYTES =                                                                                      //
    mrd_size_max(sizeof(IcsLineStepper),                                                                                      // ICS
                 mrd_size_max(sizeof(Dxl1LineStepper),                                                                        // DYNAMIXEL 1.0
                              mrd_size_max(sizeof(Dxl2LineStepper),                                                           // DYNAMIXEL 2.0
                                           mrd_size_max(sizeof(FtcLineStepper),                                               // FEETECH
                                                        mrd_size_max(sizeof(FtbLineStepper),                                  // FUTABA
                                                                     mrd_size_max(sizeof(PmxLineStepper),                     // PMX
                                                                                  mrd_size_max(sizeof(XbusLineStepper),       // XBUS
                                                                                               sizeof(HtcLineStepper)))))))); // Hitec

/// @brief 1系統分のステッパー(MrdLineStepperの各実装)を置く領域.
///        ステッパーは毎フレーム作り直すので, スタックではなくこの静的な領域に置く(placement new).
struct MrdLineStepperBuf {
  alignas(8) uint8_t m_raw[MRD_STEPPER_BUF_BYTES];
};

/// @brief 系統のサーボタイプに応じたステッパーを a_buf に生成する.
/// @param a_line 系統(L or R).
/// @param a_type 系統のサーボタイプ.
/// @param a_buf 生成先.
/// @param a_meridim Meridimデータの参照.
/// @param a_sv サーボパラメータ.
/// @return 生成したステッパー. 未対応のタイプ(サーボなしを含む)ならnullptr.
///         使い終わったら ~MrdLineStepper() を呼ぶこと.
MrdLineStepper *mrd_servo_stepper_make(UartLine a_line, int a_type, MrdLineStepperBuf &a_buf,
                                       Meridim90Union &a_meridim, ServoParam &a_sv) {
  static_assert(alignof(FtcLineStepper) <= 8 && alignof(Dxl2LineStepper) <= 8 && alignof(Dxl1LineStepper) <= 8 &&
                    alignof(FtbLineStepper) <= 8 && alignof(IcsLineStepper) <= 8 && alignof(PmxLineStepper) <= 8 &&
                    alignof(XbusLineStepper) <= 8 && alignof(HtcLineStepper) <= 8,
                "MrdLineStepperBuf is aligned to 8 bytes");
  // パラメータ系コマンドの実行用のマウント状態(パラメータ系コマンドのスロットを除かない)
  const int *all_mount_tmp = mrd_servo_line_mount(a_line, a_type, a_sv, false);
  if (mrd_ftc_is_ftc(a_type)) {
    return new (a_buf.m_raw) FtcLineStepper(mrd_ftc_line_ref(a_line, a_meridim, a_sv), all_mount_tmp, a_sv.m_num_max);
  }
  if (a_type == DXL2) {
    return new (a_buf.m_raw) Dxl2LineStepper(mrd_dxl2_line_ref(a_line, a_meridim, a_sv), all_mount_tmp, a_sv.m_num_max);
  }
  if (a_type == DXL1) {
    return new (a_buf.m_raw) Dxl1LineStepper(mrd_dxl1_line_ref(a_line, a_meridim, a_sv), all_mount_tmp, a_sv.m_num_max);
  }
  if (a_type == FTBRSX) {
    return new (a_buf.m_raw) FtbLineStepper(mrd_ftb_line_ref(a_line, a_meridim, a_sv), all_mount_tmp, a_sv.m_num_max);
  }
  if (a_type == KOICS3) {
    return new (a_buf.m_raw) IcsLineStepper(mrd_ics_line_ref(a_line, a_meridim, a_sv), all_mount_tmp, a_sv.m_num_max);
  }
  if (a_type == KOPMX) {
    return new (a_buf.m_raw) PmxLineStepper(mrd_pmx_line_ref(a_line, a_meridim, a_sv), all_mount_tmp, a_sv.m_num_max);
  }
  if (a_type == JRXBUS) {
    return new (a_buf.m_raw) XbusLineStepper(mrd_xbus_line_ref(a_line, a_meridim, a_sv), a_sv.m_num_max);
  }
  if (a_type == HTCHSR) {
    return new (a_buf.m_raw) HtcLineStepper(mrd_htc_line_ref(a_line, a_meridim, a_sv), all_mount_tmp, a_sv.m_num_max,
                                          mrd_htc_line(a_line));
  }
  return nullptr;
}

//==================================================================================================
//  Servo 関連の処理
//==================================================================================================

//------------------------------------------------------------------------------------
//  各UARTの開始
//------------------------------------------------------------------------------------

/// @brief 1系統のサーボの通信を, サーボタイプのプロトコルで開始する(接続の確認と初期設定を含む).
/// @param a_line 系統(L: Serial1, R: Serial2).
/// @param a_servo_type サーボタイプ.
/// @param a_sv サーボパラメータ.
/// @return 開始できればtrue. PWM(スロット単位で使う)と未対応のタイプはfalse.
bool mrd_servo_begin(UartLine a_line, int a_servo_type, ServoParam &a_sv) {
  if (a_line != L && a_line != R) {
    return false;
  }
  const char *name_tmp = (a_line == L) ? "L" : "R";
  const MrdSvLine ln_tmp = mrd_sv_line(a_sv, a_line);
  const int *id_tmp = ln_tmp.m_id;
  const int *mount_tmp = mrd_servo_line_mount(a_line, a_servo_type, a_sv);
  const int num_tmp = a_sv.m_num_max;
  switch (a_servo_type) {
  case FTBRSX:
    return mrd_ftb_line(a_line).begin(name_tmp, mount_tmp, id_tmp, num_tmp);
  case DXL1:
    return mrd_dxl1_line(a_line).begin(name_tmp, mount_tmp, id_tmp, num_tmp);
  case DXL2:
    return mrd_dxl2_line(a_line).begin(name_tmp, mount_tmp, id_tmp, num_tmp);
  case KOICS3: // begin() はUARTの設定だけで, 失敗しても続ける(応答がなければエラーとして数える)
    mrd_ics_line(a_line).begin();
    return true;
  case KOPMX: // RS-485変換を介して接続する
    return mrd_pmx_line(a_line).begin(name_tmp, mount_tmp, id_tmp, num_tmp);
  case JRXBUS:
    return mrd_xbus_line(a_line).begin(name_tmp, mount_tmp, id_tmp, num_tmp);
  case HTCHSR:
    return mrd_htc_line(a_line).begin(name_tmp, mount_tmp, id_tmp, num_tmp);
  case FTCSTS:
  case FTCSCS: // STS/SCSはスロットごとのタイプ(IXL_MT/IXR_MT)に従う. 混ざる場合は現在位置を交互に読む
    return mrd_ftc_line(a_line).begin(name_tmp, mount_tmp, ln_tmp.m_type, id_tmp, num_tmp, a_servo_type);
  default: // PWM(1/11)はUARTの系統ではなくスロット単位で使う(sv_pwm.h). 未対応のタイプもここ
    return false;
  }
}

//------------------------------------------------------------------------------------
//  サーボ通信フォーメーションの分岐
//------------------------------------------------------------------------------------

/// @brief 指定されたサーボにコマンドを分配する.
/// @param a_meridim サーボの動作パラメータを含むMeridim配列.
/// @param a_l_type L系統のサーボタイプ.
/// @param a_r_type R系統のサーボタイプ.
/// @param a_sv サーボパラメータの構造体.
/// @return サーボの駆動が成功した場合はtrueを, 失敗した場合はfalseを返す.
bool mrd_servo_drive_lite(Meridim90Union &a_meridim, int a_l_type, int a_r_type, ServoParam &a_sv) {
  mrd_servo_frame++;
  mrd_servo_prm_prepare(a_meridim, a_l_type, a_r_type, a_sv); // パラメータ系コマンドの実行待ちを決める
  mrd_pwm_drive(a_meridim, a_sv);                             // PWM出力(本体ピン/PCA9685). UARTのサーボが現在位置で上書きする前の指令値を使う

  // 系統ごとのプロトコルで1回ずつの送受信を作り, L/R系統で並行して実行する.
  // プロトコルの組み合わせは自由で, 片方がサーボなしでもよい.
  // ステッパーはDYNAMIXELで約700byteあるので, ループタスクのスタックではなく静的領域に置く(メインループからのみ呼ぶ)
  static MrdLineStepperBuf buf_tmp[2];
  MrdLineStepper *const st_tmp[2] = {
      mrd_servo_stepper_make(L, a_l_type, buf_tmp[0], a_meridim, a_sv),
      mrd_servo_stepper_make(R, a_r_type, buf_tmp[1], a_meridim, a_sv)};
  // PWM(1/11)はUARTのステッパーを持たない(上の mrd_pwm_drive でスロットごとに動かす). ここではサーボなしと同じに扱う
  const bool l_none_tmp = (a_l_type == NOSERVO || mrd_servo_is_pwm_type(a_l_type));
  const bool r_none_tmp = (a_r_type == NOSERVO || mrd_servo_is_pwm_type(a_r_type));
  const bool ok_tmp = (st_tmp[0] != nullptr || l_none_tmp) && (st_tmp[1] != nullptr || r_none_tmp) &&
                      (st_tmp[0] != nullptr || st_tmp[1] != nullptr); // 未対応のサーボタイプを含む場合は駆動しない
  for (int l = 0; l < 2; l++) {
    if (mrd_servo_skip_reads_frame && st_tmp[l] != nullptr) { // マスターコマンド2で位置を読まない(前回の値を使う)
      st_tmp[l]->skip_reads();
    }
  }
  mrd_servo_skip_reads_frame = false;
  if (ok_tmp) {
    mrd_servo_lines_run(st_tmp, 2);
  }
  for (int l = 0; l < 2; l++) {
    if (st_tmp[l] != nullptr) {
      st_tmp[l]->~MrdLineStepper();
    }
  }
  return ok_tmp;
}

/// @brief 1スロット分の返信値(Meridimのコマンドと角度)を送信配列に格納する.
///        PWM専用スロット(種類1/11)は指令値, マウントしたサーボは現在位置(戻り値のないサーボは指令値)を返す.
///        マウントしていないスロットは, SERVO_UNMOUNT_REPLY が0ならコマンド・角度とも0にする(目標値も0).
///        1なら受信した値のまま書き換えない.
/// @param a_meridim 送信用のMeridim配列(受信データのコピー).
/// @param a_origidx 系統の先頭インデックス(MRD_L_ORIGIDX or MRD_R_ORIGIDX).
/// @param a_ix スロット番号.
/// @param a_type スロットの種類(IXL_MT/IXR_MT. 範囲外は0).
/// @param a_mounted UARTの系統でサーボを駆動したスロットか.
/// @param a_tgt スロットの現在位置または指令値(degree). 範囲外はnullptr.
/// @param a_prm スロットのパラメータ系コマンド・車輪・スルーの状態(nullptrならなし).
///        パラメータ系コマンドと車輪はその結果(車輪は現在速度)をVALに, 結果がエラー値ならコマンドのbit14を立てて返す.
///        スルーは受信した値をそのまま返す.
void mrd_servo_slot_reply(Meridim90Union &a_meridim, int a_origidx, int a_ix, int a_type, bool a_mounted,
                          float *a_tgt, const MrdServoParamSlot *a_prm = nullptr) {
  short &cmd_tmp = a_meridim.sval[a_origidx + a_ix * 2];     // このスロットのコマンド
  short &val_tmp = a_meridim.sval[a_origidx + 1 + a_ix * 2]; // このスロットの値
  const bool used_tmp = a_tgt != nullptr && (a_mounted || mrd_servo_is_pwm_type(a_type));
  const uint8_t mode_tmp = (a_prm != nullptr) ? a_prm->m_mode : uint8_t(MRD_SLOT_NORMAL);
  if (used_tmp && mode_tmp == MRD_SLOT_THROUGH) {
    return; // スルーは受信した値をそのまま返す
  }
  if (used_tmp && (mode_tmp == MRD_SLOT_PARAM || mode_tmp == MRD_SLOT_WHEEL)) {
    // パラメータ系コマンド・車輪は結果を返す. 結果がエラー値ならbit14を立てる
    cmd_tmp = mrd_servo_prm_is_err(a_prm->m_result) ? short(cmd_tmp | MRD_PRM_ERR_FLAG) : short(cmd_tmp & ~MRD_PRM_ERR_FLAG);
    val_tmp = a_prm->m_result;
    return;
  }
  if (used_tmp) {
    val_tmp = mrd.float2HfShort(*a_tgt); // 最新のサーボ角度(degree)
    return;
  }
  // マウントしていないスロット
  if (SERVO_UNMOUNT_REPLY) {
    return; // 受信した値をそのまま返す
  }
  if (a_tgt != nullptr) {
    *a_tgt = 0;
  }
  cmd_tmp = 0;
  val_tmp = 0;
}

//------------------------------------------------------------------------------------
//  各種オペレーション
//------------------------------------------------------------------------------------

/// @brief 第一引数のMeridim配列のすべてのサーボモーターをオフ(フリー状態)に設定する.
/// @param a_meridim サーボの動作パラメータを含むMeridim配列.
/// @param a_disp "All servos torque off." を表示するか.
/// @return 設定完了時にtrueを返す.
bool mrd_servo_all_off(Meridim90Union &a_meridim, bool a_disp = true) {
  for (int i = 0; i < MRD_SERVO_SLOTS; i++) {
    a_meridim.sval[MRD_L_ORIGIDX + i * 2] = 0; // サーボのコマンドをオフに設定
    a_meridim.sval[MRD_R_ORIGIDX + i * 2] = 0;
  }
  if (a_disp) {
    Serial.println("All servos torque off.");
  }
  return true;
}

/// @brief 1スロットのトリムと回転方向を変える. いまの姿勢(サーボ側の角度)が変わらないように,
///        指令値・前回の値・前回の指令値・立ち上げの開始角度を, 新しいトリムと回転方向の角度に換算する.
///        サーボ側の角度 = トリム + 回転方向 × 角度(mrd_servo_deg2pos, mrd.Deg2Krs と同じ).
/// @param a_sv サーボパラメータ.
/// @param a_line 系統(L or R).
/// @param a_ix スロット番号.
/// @param a_new_trim 新しいトリム(degree).
/// @param a_new_cw 新しい回転方向(1 or -1).
void mrd_servo_retrim(ServoParam &a_sv, UartLine a_line, int a_ix, float a_new_trim, int a_new_cw) {
  const MrdSvLine ln_tmp = mrd_sv_line(a_sv, a_line);
  float &trim_tmp = ln_tmp.m_trim[a_ix];
  int &cw_tmp = ln_tmp.m_cw[a_ix];
  float *const angles_tmp[] = {&ln_tmp.m_tgt[a_ix], &ln_tmp.m_tgt_past[a_ix], &ln_tmp.m_cmd_past[a_ix], &ln_tmp.m_rise_from[a_ix]};
  const int new_cw_tmp = (a_new_cw < 0) ? -1 : 1;
  for (float *angle_tmp : angles_tmp) {
    *angle_tmp = (trim_tmp + cw_tmp * *angle_tmp - a_new_trim) * new_cw_tmp;
  }
  trim_tmp = a_new_trim;
  cw_tmp = new_cw_tmp;
}

/// @brief トルクオン時のゆっくり立ち上げの時間を変える(既定は MRD_SERVO_RISE_MS).
/// @param a_sv サーボパラメータ.
/// @param a_line 系統(L or R).
/// @param a_ix スロット番号(0 から MRD_SERVO_SLOTS-1).
/// @param a_ms 立ち上げの時間(ms). 0なら立ち上げなし(SERVO_STEP_MAX の制限だけ).
/// @return 設定できた場合はtrue.
bool mrd_servo_set_rise_ms(ServoParam &a_sv, UartLine a_line, int a_ix, uint16_t a_ms) {
  if (a_ix < 0 || a_ix >= MRD_SERVO_SLOTS || (a_line != L && a_line != R)) {
    return false;
  }
  mrd_sv_line(a_sv, a_line).m_rise_ms[a_ix] = a_ms;
  return true;
}

/// @brief サーボパラメータからエラーのあるサーボのインデックス番号を作る.
/// @param a_sv サーボパラメータの構造体.
/// @return uint8_tで番号を返す.
///         100-114(L系統 0-14), 200-214(R系統 0-14). 複数あればインデックスの大きいもの(同じなら R系統). なければ0.
uint8_t mrd_servo_errcode_make_lite(const ServoParam &a_sv) {
  uint8_t servo_ix_tmp = 0;
  for (int i = 0; i < a_sv.m_num_max; i++) {
    if (a_sv.m_ixl_stat[i]) {
      servo_ix_tmp = uint8_t(i + 100);
    }
    if (a_sv.m_ixr_stat[i]) {
      servo_ix_tmp = uint8_t(i + 200);
    }
  }
  return servo_ix_tmp;
}

#endif // __MERIDIAN_SERVO_DISTRIBUTOR_H__
