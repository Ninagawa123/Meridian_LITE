#ifndef __MERIDIAN_GYRO_H__
#define __MERIDIAN_GYRO_H__

// ヘッダファイルの読み込み
#include "config.h"
#include "main.h"

//==================================================================================================
//  ジャイロ補正(ジャイロミキシング)
//==================================================================================================
// スロットごとに, 使うジャイロの軸とゲインを持つ(近藤科学 KRG/RCB-4 のミキシングと同じ考え方).
//   補正 = ゲイン × (角速度 ∓ 不感帯). |角速度| が不感帯以下なら0.
//   不感帯の分を引くので, 境目で値が飛ばない. 補正は ±上限 で止め, 目標値(degree)に足す.
// 角速度は ahrs.m_result[3..5](deg/s). ゲインの単位は degree / (deg/s) で, 符号で向きが決まる.
// 足すのはトルクオン(コマンド1)で動かしているスロットだけ(マウントしたサーボとPWMのスロット).
// 起動時にIMU/AHRSが見つからなかったときと, 値が止まっているとき(mrd_gyro_stale_update)は足さない.
// main.cpp [7-3] で, ゆっくり立ち上げと SERVO_STEP_MAX の制限の後に足す.
// 移動量の制限の基準になる前回の指令値は補正前の値なので, 補正がフレームごとに積み上がらない.
// 設定はEEPROMに保存しない. 起動シーケンスから mrd_gyro_set() / mrd_gyro_set_limit() で設定する.

/// @brief 使うジャイロの軸.
enum MrdGyroAxis {
  MRD_GYRO_AXIS_OFF = 0, // 無効
  MRD_GYRO_AXIS_X = 1,   // ジャイロx(Meridim[5])
  MRD_GYRO_AXIS_Y = 2,   // ジャイロy(Meridim[6])
  MRD_GYRO_AXIS_Z = 3    // ジャイロz(Meridim[7])
};

/// @brief ジャイロ補正の状態.
struct MrdGyroState {
  bool m_imu_ok = false;              // 起動時にIMU/AHRSが見つかったか
  uint32_t m_last_cnt = 0;            // 前回見た ahrs.m_result_cnt
  unsigned long m_last_change_ms = 0; // ahrs.m_result_cnt が最後に変わった時刻(ms)
};
MrdGyroState gyro_state;

/// @brief IMU/AHRSの値が止まったとみなす時間(ms). 50ms と IMUAHRS_INTERVAL の3倍の長いほう.
inline unsigned long mrd_gyro_stale_ms() {
  return max(50UL, 3UL * (unsigned long)IMUAHRS_INTERVAL);
}

/// @brief 全スロットのジャイロ補正を既定値にする(軸0, ゲイン0, 上限 MRD_GYRO_LIMIT_DEG, 不感帯 MRD_GYRO_DEADBAND_DPS).
///        setup() で, IMU/AHRSの初期化の後に呼ぶ.
/// @param a_sv サーボパラメータ.
/// @param a_imu_ok 起動時にIMU/AHRSが見つかったか.
void mrd_gyro_init(ServoParam &a_sv, bool a_imu_ok) {
  for (int i = 0; i < MRD_SERVO_SLOTS; i++) {
    a_sv.m_ixl_gyro_axis[i] = MRD_GYRO_AXIS_OFF;
    a_sv.m_ixr_gyro_axis[i] = MRD_GYRO_AXIS_OFF;
    a_sv.m_ixl_gyro_gain[i] = 0;
    a_sv.m_ixr_gyro_gain[i] = 0;
    a_sv.m_ixl_gyro_limit[i] = MRD_GYRO_LIMIT_DEG;
    a_sv.m_ixr_gyro_limit[i] = MRD_GYRO_LIMIT_DEG;
    a_sv.m_ixl_gyro_deadband[i] = MRD_GYRO_DEADBAND_DPS;
    a_sv.m_ixr_gyro_deadband[i] = MRD_GYRO_DEADBAND_DPS;
  }
  gyro_state.m_imu_ok = a_imu_ok && (MOUNT_IMUAHRS != NO_IMU);
  gyro_state.m_last_cnt = 0;
  gyro_state.m_last_change_ms = millis();
}

/// @brief 1スロットの使うジャイロの軸とゲインを設定する.
/// @param a_sv サーボパラメータ.
/// @param a_line 系統(L or R).
/// @param a_ix スロット番号(0 から MRD_SERVO_SLOTS-1).
/// @param a_axis 使うジャイロの軸(MrdGyroAxis). 0:無効, 1:x, 2:y, 3:z.
/// @param a_gain ゲイン(degree / (deg/s)). 負なら逆向き.
/// @return 設定できた場合はtrue. 範囲外なら何も変えずにfalse.
bool mrd_gyro_set(ServoParam &a_sv, UartLine a_line, int a_ix, int a_axis, float a_gain) {
  if (a_ix < 0 || a_ix >= MRD_SERVO_SLOTS || (a_line != L && a_line != R) || a_axis < MRD_GYRO_AXIS_OFF ||
      a_axis > MRD_GYRO_AXIS_Z || !isfinite(a_gain)) {
    return false;
  }
  const MrdSvLine ln_tmp = mrd_sv_line(a_sv, a_line);
  ln_tmp.m_gyro_axis[a_ix] = uint8_t(a_axis);
  ln_tmp.m_gyro_gain[a_ix] = a_gain;
  return true;
}

/// @brief 1スロットのジャイロ補正の上限と不感帯を設定する.
/// @param a_sv サーボパラメータ.
/// @param a_line 系統(L or R).
/// @param a_ix スロット番号(0 から MRD_SERVO_SLOTS-1).
/// @param a_limit_deg 補正の上限(±degree). 0以上.
/// @param a_deadband_dps 不感帯(±deg/s). 0以上.
/// @return 設定できた場合はtrue. 範囲外なら何も変えずにfalse.
bool mrd_gyro_set_limit(ServoParam &a_sv, UartLine a_line, int a_ix, float a_limit_deg, float a_deadband_dps) {
  if (a_ix < 0 || a_ix >= MRD_SERVO_SLOTS || (a_line != L && a_line != R) || !isfinite(a_limit_deg) ||
      !isfinite(a_deadband_dps) || a_limit_deg < 0 || a_deadband_dps < 0) {
    return false;
  }
  const MrdSvLine ln_tmp = mrd_sv_line(a_sv, a_line);
  ln_tmp.m_gyro_limit[a_ix] = a_limit_deg;
  ln_tmp.m_gyro_deadband[a_ix] = a_deadband_dps;
  return true;
}

/// @brief 1スロットの補正量を計算する.
/// @param a_rate 角速度(deg/s).
/// @param a_gain ゲイン(degree / (deg/s)).
/// @param a_limit_deg 補正の上限(±degree).
/// @param a_deadband_dps 不感帯(±deg/s).
/// @return 補正量(degree).
float mrd_gyro_term(float a_rate, float a_gain, float a_limit_deg, float a_deadband_dps) {
  if (!isfinite(a_rate) || fabsf(a_rate) <= a_deadband_dps) {
    return 0.0f;
  }
  const float rate_tmp = (a_rate > 0) ? a_rate - a_deadband_dps : a_rate + a_deadband_dps;
  return constrain(a_gain * rate_tmp, -a_limit_deg, a_limit_deg);
}

/// @brief IMU/AHRSの値が止まっていないかを確かめる. 毎フレーム呼ぶ.
///        ahrs.m_result_cnt が mrd_gyro_stale_ms() の間変わらなければ止まったとみなし, 1行表示する.
///        値がまた来れば元に戻し, 1行表示する. 起動時にIMU/AHRSが見つからなかったときは何もせずfalse.
/// @param a_cnt いまの ahrs.m_result_cnt(mrd_wire0_take_result で取り出したもの).
/// @param a_now_ms いまの時刻(ms).
/// @param a_serial 出力先シリアル.
/// @return 止まっていればtrue.
bool mrd_gyro_stale_update(uint32_t a_cnt, unsigned long a_now_ms, HardwareSerial &a_serial) {
  if (!gyro_state.m_imu_ok) {
    return false;
  }
  if (a_cnt != gyro_state.m_last_cnt) {
    gyro_state.m_last_cnt = a_cnt;
    gyro_state.m_last_change_ms = a_now_ms;
  }
  const bool stale_tmp = (a_now_ms - gyro_state.m_last_change_ms >= mrd_gyro_stale_ms());
  if (stale_tmp != flg.m_imu_stale) {
    flg.m_imu_stale = stale_tmp;
    if (stale_tmp) {
      a_serial.printf("WARNING: IMU/AHRS data stopped for %lu ms: gyro mixing off.\n", mrd_gyro_stale_ms());
    } else {
      a_serial.println("IMU/AHRS data again: gyro mixing on.");
    }
  }
  return stale_tmp;
}

/// @brief トルクオンのスロットの目標値(m_ixl_tgt / m_ixr_tgt)にジャイロ補正を足す. main.cpp [7-3] で毎フレーム呼ぶ.
/// @param a_sv サーボパラメータ.
/// @param a_meridim サーボのコマンドを読むMeridim配列([7-2] の後のもの).
/// @param a_ahrs_result IMU/AHRSの値(mrd_wire0_take_result で取り出したもの). [3..5] がジャイロの x, y, z.
void mrd_gyro_apply(ServoParam &a_sv, const Meridim90Union &a_meridim, const float *a_ahrs_result) {
  if (!gyro_state.m_imu_ok || flg.m_imu_stale) {
    return;
  }
  for (UartLine line_tmp : {L, R}) {
    const MrdSvLine ln = mrd_sv_line(a_sv, line_tmp);
    const bool line_on_tmp = ln.m_line_type != NOSERVO;
    for (int i = 0; i < a_sv.m_num_max; i++) {
      const int axis_i_tmp = ln.m_gyro_axis[i];
      // 動かすスロットは [9-1] と同じ. 系統のマウントしたサーボか, PWMのスロット(系統のタイプによらず動かす)
      const bool driven_tmp = (line_on_tmp && ln.m_mount[i]) || mrd_servo_is_pwm_type(ln.m_mt[i]);
      if (axis_i_tmp == MRD_GYRO_AXIS_OFF || axis_i_tmp > MRD_GYRO_AXIS_Z || !driven_tmp ||
          !mrd_servo_cmd_is_on(a_meridim.sval[ln.m_orig + i * 2])) {
        continue;
      }
      ln.m_tgt[i] += mrd_gyro_term(a_ahrs_result[2 + axis_i_tmp], ln.m_gyro_gain[i], ln.m_gyro_limit[i], ln.m_gyro_deadband[i]);
    }
  }
}

#endif // __MERIDIAN_GYRO_H__
