#ifndef __MERIDIAN_UTILITY_H__
#define __MERIDIAN_UTILITY_H__

// ヘッダファイルの読み込み
#include "config.h"
#include "main.h"

//==================================================================================================
// Utility ごく小規模な汎用関数
//==================================================================================================

/// @brief 配列の中で0以外が入っている最大のIndexを求める.
/// @param a_arr 配列.
/// @param a_size 配列の長さ.
/// @return 0以外が入っている最大のIndex+1. すべて0の場合は1を返す.
int mrd_used_slot_cnt(const int a_arr[], int a_size) {
  int max_idx_tmp = 0;
  for (int i = 0; i < a_size; ++i) {
    if (a_arr[i] != 0) {
      max_idx_tmp = i;
    }
  }
  return max_idx_tmp + 1;
}

/// @brief 指定された位置のビットをセットする(16ビット変数用).
/// @param a_byte ビットをセットする16ビットの変数(参照渡し).
/// @param a_bit_pos セットするビットの位置(0から15).
/// @return なし.
inline void mrd_set_bit16(uint16_t &a_byte, uint16_t a_bit_pos) { a_byte |= (1 << a_bit_pos); }

/// @brief 指定された位置のビットをクリアする(16ビット変数用).
/// @param a_byte ビットをクリアする16ビットの変数(参照渡し).
/// @param a_bit_pos クリアするビットの位置(0から15).
/// @return なし.
inline void mrd_clear_bit16(uint16_t &a_byte, uint16_t a_bit_pos) { a_byte &= ~(1 << a_bit_pos); }

/// @brief 系統の列挙型(L, R, C)から名前の文字列を得る.
/// @param a_line 系統(UartLine).
/// @return "L", "R", "C" のどれか. それ以外は "Unknown".
const char *mrd_get_line_name(UartLine a_line) {
  switch (a_line) {
  case L:
    return "L";
  case R:
    return "R";
  case C:
    return "C";
  default:
    return "Unknown";
  }
}

//------------------------------------------------------------------------------------
//  エラー停止
//------------------------------------------------------------------------------------

/// @brief エラーメッセージを表示し, LEDを点滅させたままシステムを停止する.
/// @param a_led エラー通知用LEDのピン番号(負ならLEDなし. ピンをPWM等に使う場合).
/// @param a_msg エラーメッセージ.
/// @param a_serial 出力先シリアルの指定.
void mrd_err_stop(int a_led, const char *a_msg, HardwareSerial &a_serial) {
  a_serial.println(a_msg);
  while (1) {
    mrd_led_write(a_led, HIGH);
    delay(250);
    mrd_led_write(a_led, LOW);
    delay(250);
  }
}

//------------------------------------------------------------------------------------
//  meriput / meridimへのデータ書き込み
//------------------------------------------------------------------------------------

/// @brief meridim配列のチェックサムを算出して[len-1]に書き込む.
/// @param a_meridim Meridim配列の共用体(参照渡し).
/// @param a_len Meridim配列の長さ(既定は90).
/// @return 常にtrueを返す.
bool mrd_meriput90_cksm(Meridim90Union &a_meridim, int a_len = 90) {
  int cksm_tmp = 0;
  for (int i = 0; i < a_len - 1; i++) {
    cksm_tmp += int(a_meridim.sval[i]);
  }
  a_meridim.sval[a_len - 1] = short(~cksm_tmp);
  return true;
}

/// @brief 指令値の1フレームあたりの変化量を制限する.
/// @param a_tgt 目標値(degree).
/// @param a_base 基準値(degree. 前回の指令値など).
/// @param a_step_max 1フレームあたりの最大変化量(degree).
/// @return 基準値から a_step_max 以内に制限した値.
float mrd_step_limit(float a_tgt, float a_base, float a_step_max) {
  return constrain(a_tgt, a_base - a_step_max, a_base + a_step_max);
}

/// @brief ゆっくり立ち上げの途中の目標値. 開始角度から目標値へ, 時間 a_rise_ms でなめらかに(smoothstep)近づける.
///        smoothstep: s = t*t*(3-2t) (t = 経過時間/立ち上げ時間). 動き始めと終わりの速さが0になる.
/// @param a_tgt 目標値(degree).
/// @param a_from 開始角度(degree).
/// @param a_elapsed_ms 立ち上げを始めてからの時間(ms).
/// @param a_rise_ms 立ち上げの時間(ms). 0なら立ち上げなし(すぐ目標値).
/// @return 今回の目標値(degree).
float mrd_rise_tgt(float a_tgt, float a_from, unsigned long a_elapsed_ms, unsigned long a_rise_ms) {
  if (a_elapsed_ms >= a_rise_ms) {
    return a_tgt; // 立ち上げ終わり(a_rise_ms が0のときも)
  }
  const float t_tmp = float(a_elapsed_ms) / float(a_rise_ms);
  const float s_tmp = t_tmp * t_tmp * (3.0f - 2.0f * t_tmp);
  return a_from + (a_tgt - a_from) * s_tmp;
}

#endif //__MERIDIAN_UTILITY_H__
