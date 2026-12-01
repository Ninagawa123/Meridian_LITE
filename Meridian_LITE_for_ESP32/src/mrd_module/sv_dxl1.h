#ifndef __MERIDIAN_SERVO_DYNAMIXEL1_H__
#define __MERIDIAN_SERVO_DYNAMIXEL1_H__

#include "config.h"
#include "main.h"
#include "sv_base.h" // サーボ通信の土台と共通部品. 本ファイルは mrd_servo.h から読み込まれる
#include "sv_ftc.h"  // パケットの生成(FEETECHと同じ形式)

//==================================================================================================
//  DYNAMIXEL Protocol 1.0 プロトコル層 (半二重UART上で動作)
//==================================================================================================
//
// 対象: AX(AX-12A/12W/18A), RX(RX-24F/28/64), EX-106+, MX(MX-12W/28/64/106, Protocol 1.0ファームウェア).
//       機種はモデル番号(アドレス0)で判別する. 位置値: AX/RX 0-1023=300deg(中央512), EX 0-4095=251deg,
//       MX 0-4095=360deg(中央2048). (ROBOTIS e-Manual)
// パケットはFEETECHと同じ形式(FF FF ID LEN INST PARAM CHK, CHK=~合計)のため, sv_ftc.h の生成・検証を使う.
//
// 1フレームの処理:
//   [1] 目標位置: SyncWrite(アドレス30, 2バイト). トルクONのサーボのみ.
//   [2] トルク: ON/OFFが変わったサーボだけSyncWrite(アドレス24). MRD_SERVO_TORQUE_REFRESH_FRAMES ごとに全サーボ.
//   [3] 現在位置: 1台ずつREAD(アドレス36, 2バイト). SyncReadがなく, BulkReadはMXのみのため.
//   1フレームに目標位置を送るサーボ数は SERVO_DXL1_SEND_PER_FRAME 台, 現在位置を読むサーボ数は
//   SERVO_DXL1_READ_PER_FRAME 台までとし, 超える場合は次のフレームで続きを処理する(送らないサーボは前の目標位置のまま,
//   読まないサーボは前回の値). これからトルクONにするサーボは台数に数えず必ず目標位置を送る.
//   機種が分からないサーボ(起動時に応答しなかった)は, 位置の尺度が決まらないため目標位置・トルクを送らず,
//   [3] で現在位置の代わりに機種番号(アドレス0)を読む. 読めた次のフレームから通常どおり動かす.
//   移動速度(アドレス32)は書き換えない(関節モードでは0が最大速度).
//
// 起動時: 応答遅延時間(アドレス5, 初期値250=500us)が0でなければ0にする(SERVO_DXL_FIX_RETURN_DELAY).

#ifndef SERVO_DXL1_READ_PER_FRAME
#define SERVO_DXL1_READ_PER_FRAME 15 // 1フレームに現在位置を読むサーボ数(config.h)
#endif
#ifndef SERVO_DXL1_SEND_PER_FRAME
#define SERVO_DXL1_SEND_PER_FRAME 15 // 1フレームに目標位置を送るサーボ数(config.h)
#endif

#define DXL1_REG_MODEL_NUMBER     0
#define DXL1_REG_RETURN_DELAY     5
#define DXL1_REG_TORQUE_ENABLE    24
#define DXL1_REG_GOAL_POS         30
#define DXL1_REG_MOVING_SPEED     32
#define DXL1_REG_PRESENT_POS      36
#define DXL1_REG_PRESENT_SPEED    38

/// @brief モデル番号から, 位置値の分解能・角度範囲・速度の単位を求める.
struct Dxl1Model {
  float m_res;   // 位置値の段数
  float m_range; // 位置値の全範囲の角度(deg)
  float m_rpm;   // 速度の単位(rpm)
  bool m_mx;     // MXシリーズか(PIDゲイン等がある)
};

inline Dxl1Model mrd_dxl1_model(uint16_t a_model) {
  switch (a_model) {
  case 29:  // MX-28
  case 310: // MX-64
  case 320: // MX-106
    return {4096.0f, 360.0f, 0.114f, true};
  case 360: // MX-12W
    return {4096.0f, 360.0f, 0.916f, true};
  case 107: // EX-106+
    return {4096.0f, 250.92f, 0.111f, false};
  default: // AX, RX, 不明
    return {1024.0f, 300.0f, 0.111f, false};
  }
}

/// @brief 機種の位置値の尺度. 中央(AX/RX:512, MX:2048)が0deg.
inline MrdPosScale mrd_dxl1_scale(const Dxl1Model &a_m) { return {a_m.m_res / a_m.m_range, a_m.m_res * 0.5f, 0.0f, a_m.m_res - 1.0f}; }

inline int mrd_dxl1_deg2pos(float a_degree, float a_trim, int a_cw, const Dxl1Model &a_m) {
  return mrd_servo_scale_deg2pos(a_degree, a_trim, a_cw, mrd_dxl1_scale(a_m));
}

/// @brief 位置値を角度(degree)に変換する.
inline float mrd_dxl1_pos2deg(int a_pos, float a_trim, int a_cw, const Dxl1Model &a_m) {
  return mrd_servo_scale_pos2deg(a_pos, a_trim, a_cw, mrd_dxl1_scale(a_m));
}

//------------------------------------------------------------------------------------
//  DYNAMIXEL Protocol 1.0 サーボ1系統分のクラス
//------------------------------------------------------------------------------------

class Dynamixel1HalfDuplexClass : public MrdServoLineClass {
public:
  /// @param a_uart 使用する半二重UART.
  /// @param a_baud 通信速度bps(サーボの設定に合わせる. AXの初期値は1M, MX/RXは57600).
  Dynamixel1HalfDuplexClass(MrdHalfDuplexUart &a_uart, unsigned long a_baud) : MrdServoLineClass(a_uart, a_baud) {}

  /// @brief UARTを開始(8N1)し, 接続されたサーボのモデル番号を読み, 応答遅延時間を0にする.
  bool begin(const char *a_line_name, const int *a_mount, const int *a_id, int a_num) {
    m_state.reset();
    memset(m_model, 0, sizeof(m_model));
    if (!m_uart.begin(m_baud, SERIAL_8N1)) {
      return false;
    }
    for (int i = 0; i < a_num && i < MRD_SERVO_SLOTS; i++) {
      if (!a_mount[i]) {
        continue;
      }
      // 範囲外のIDは送らない(254はブロードキャストになる)
      if (!mrd_servo_slot_print_id(a_line_name, "DXL1", i, a_id[i], mrd_ftc_id_valid(a_id[i]), "invalid ID (0-253)")) {
        continue;
      }
      const uint8_t id_tmp = a_id[i];
      uint8_t data_tmp[2] = {0, 0};
      if (!mrd_servo_boot_try([&] { return read(id_tmp, DXL1_REG_MODEL_NUMBER, data_tmp, 2); })) {
        Serial.println("no response");
        continue;
      }
      m_model[i] = data_tmp[0] | (data_tmp[1] << 8);
      Serial.print("model ");
      Serial.print(m_model[i]);
      uint8_t delay_tmp = 0;
      if (read(id_tmp, DXL1_REG_RETURN_DELAY, &delay_tmp, 1)) {
        Serial.print(" return delay ");
        Serial.print(delay_tmp * 2);
        Serial.print("us");
        if (delay_tmp != 0 && SERVO_DXL_FIX_RETURN_DELAY) {
          const uint8_t zero_tmp = 0;
          Serial.print(write(id_tmp, DXL1_REG_RETURN_DELAY, &zero_tmp, 1) ? " -> 0us" : " -> fix failed");
        }
      }
      Serial.println();
    }
    return true;
  }

  /// @brief メモリを読み出す(1回の送受信).
  bool read(uint8_t a_id, uint8_t a_addr, uint8_t *a_data, uint8_t a_len) {
    uint8_t tx_tmp[8];
    uint8_t rx_tmp[6 + 16];
    const size_t rx_len_tmp = 6 + a_len;
    if (rx_len_tmp > sizeof(rx_tmp)) {
      return false;
    }
    mrd_ftc_pkt_make_read(tx_tmp, a_id, a_addr, a_len);
    if (!m_uart.xfer(tx_tmp, 8, rx_tmp, rx_len_tmp) || !mrd_ftc_reply_ck(rx_tmp, rx_len_tmp, a_id, tx_tmp, &m_uart)) {
      return false;
    }
    memcpy(a_data, &rx_tmp[5], a_len);
    return true;
  }

  /// @brief メモリに書き込み, 応答を確認する(1回の送受信).
  bool write(uint8_t a_id, uint8_t a_addr, const uint8_t *a_data, uint8_t a_len) {
    uint8_t tx_tmp[7 + 16];
    uint8_t rx_tmp[6];
    if (a_len > 16) {
      return false;
    }
    const size_t len_tmp = mrd_ftc_pkt_make_write(tx_tmp, a_id, a_addr, a_data, a_len);
    return m_uart.xfer(tx_tmp, len_tmp, rx_tmp, 6) && mrd_ftc_reply_ck(rx_tmp, 6, a_id, tx_tmp, &m_uart) && rx_tmp[4] == 0;
  }

  /// @brief 各スロットのモデル番号(起動時か駆動処理の[3]で読んだもの. 0:まだ応答なし).
  uint16_t m_model[MRD_SERVO_SLOTS] = {0};
};

//==================================================================================================
//  DYNAMIXEL Protocol 1.0 サーボの駆動処理
//==================================================================================================

/// @brief 系統のDYNAMIXEL Protocol 1.0 サーボクラス.
inline Dynamixel1HalfDuplexClass &mrd_dxl1_line(UartLine a_line) { return (a_line == L) ? dxl1_l : dxl1_r; }

/// @brief 系統の参照を作る.
MrdServoLineRef mrd_dxl1_line_ref(UartLine a_line, Meridim90Union &a_meridim, ServoParam &a_sv) {
  return mrd_servo_line_ref(a_line, DXL1, mrd_dxl1_line(a_line).uart(), mrd_dxl1_line(a_line).m_state, a_meridim, a_sv);
}

//------------------------------------------------------------------------------------
//  パラメータ系コマンド (番号と値の形式は tasks/servo_param_plan.md)
//------------------------------------------------------------------------------------

/// @brief パラメータ系コマンドの対応表. EEPROMは書いた時点で保存される(35は成功を返す).
MrdParamReg mrd_dxl1_prm_reg(uint8_t a_cmd, const Dxl1Model &a_m, uint16_t a_model) {
  const bool cur_tmp = (a_model == 310 || a_model == 320);   // MX-64/106 のみ電流(68)がある
  const bool cm_tmp = (!a_m.m_mx && a_model != 0);           // コンプライアンス(26〜29)がある(機種不明は書かない)
  const float vel_k_tmp = a_m.m_rpm * 6.0f;                  // rpm → deg/s
  switch (a_cmd) {
  case 4:
  case 5:
    return mrd_prm_reg(DXL1_REG_GOAL_POS, 2, a_cmd == 4, PRM_POS);
  case 6:
    return mrd_prm_reg(DXL1_REG_PRESENT_POS, 2, false, PRM_POS);
  case 7:
    return mrd_prm_reg(42, 1, false, PRM_SCALE, 10.0f); // 0.1V → V x100
  case 12:
  case 13:
    return mrd_prm_reg(6, 2, a_cmd == 13, PRM_POS_NATIVE); // CW角度限界
  case 14:
  case 15:
    return mrd_prm_reg(8, 2, a_cmd == 15, PRM_POS_NATIVE); // CCW角度限界
  case 16:
  case 17:
    return a_m.m_mx ? mrd_prm_reg(28, 1, a_cmd == 17) : MrdParamReg(); // MX: Pゲイン
  case 18:
  case 19:
    return a_m.m_mx ? mrd_prm_reg(27, 1, a_cmd == 19) : MrdParamReg();
  case 20:
  case 21:
    return a_m.m_mx ? mrd_prm_reg(26, 1, a_cmd == 21) : MrdParamReg();
  case 22:
  case 23:
    return mrd_prm_reg(11, 1, a_cmd == 23);
  case 26: // 現在速度(bit10が回転方向)
    return mrd_prm_reg(DXL1_REG_PRESENT_SPEED, 2, false, PRM_SCALE, vel_k_tmp, PRM_BIT10);
  case 27: // 移動速度(関節モード. 0は最大速度)
    return mrd_prm_reg(DXL1_REG_MOVING_SPEED, 2, true, PRM_SCALE, vel_k_tmp);
  case 30:
  case 31:
    return mrd_prm_reg(34, 2, a_cmd == 31, PRM_SCALE, 0.1f); // トルク制限(約0.1%)
  case 36:
    return mrd_prm_reg(43, 1, false);
  case 37: // 電流(MX-64/106: 4.5mA x (値 - 2048))
    return cur_tmp ? mrd_prm_reg(68, 2, false, PRM_SCALE, 4.5f) : MrdParamReg();
  case 38:
    return mrd_prm_reg(DXL1_REG_TORQUE_ENABLE, 1, false, PRM_BOOL);
  case 54:
  case 55:
    return mrd_prm_reg(48, 2, a_cmd == 55); // パンチ
  case 56:
  case 57: // AX/RX/EX: CW/CCWコンプライアンスマージン
    return cm_tmp ? mrd_prm_reg(26, 1, a_cmd == 57, PRM_RAW, 1.0f, PRM_UNSIGNED, false, true) : MrdParamReg();
  case 60:
  case 61: // AX/RX/EX: CW/CCWコンプライアンススロープ
    return cm_tmp ? mrd_prm_reg(28, 1, a_cmd == 61, PRM_RAW, 1.0f, PRM_UNSIGNED, false, true) : MrdParamReg();
  case 70:
  case 71:
    return mrd_prm_reg(DXL1_REG_RETURN_DELAY, 1, a_cmd == 71);
  default:
    return MrdParamReg();
  }
}

/// @brief DYNAMIXEL Protocol 1.0 のパラメータ系コマンド1件分の処理.
///        3:PING, 35:ROM保存(成功を返す), それ以外はREAD/WRITE 1回. 車輪はトルクON(必要なときだけ), 移動速度(32), 現在速度(38) の順.
class Dxl1ParamOp : public MrdParamOpBase {
public:
  void begin(const MrdServoLineRef &a_ln, int a_ix, uint8_t a_cmd, int16_t a_val) {
    tgt(a_ln, a_ix, a_val);
    const uint16_t model_tmp = mrd_dxl1_line(a_ln.m_line).m_model[a_ix];
    m_model = mrd_dxl1_model(model_tmp);
    m_scale = mrd_dxl1_scale(m_model);
    if (a_cmd == 3) {
      m_step = PING;
      return;
    }
    if (model_tmp == 0) { // 機種が分からない(まだ応答していない)と値を換算できないので送らない
      finish(MRD_PRM_NO_REPLY);
      return;
    }
    if (a_cmd == 35) {
      finish(1);
      return;
    }
    if (!adopt_reg(mrd_dxl1_prm_reg(a_cmd, m_model, model_tmp))) {
      return;
    }
    if (a_cmd == 37) {
      m_current = true;
    }
    m_step = m_reg.m_write ? WRITE : READ;
  }

  /// @brief 車輪の処理. サーボはCW/CCW角度限界を0にして車輪モードにしておく. 速度は0.01rpm単位で, 回転方向補正を適用する.
  void begin_wheel(const MrdServoLineRef &a_ln, int a_ix, int16_t a_speed) {
    tgt(a_ln, a_ix, a_speed);
    const uint16_t model_tmp = mrd_dxl1_line(a_ln.m_line).m_model[a_ix];
    if (model_tmp == 0) { // 機種が分からないと速度を換算できないので送らない
      finish(MRD_PRM_NO_REPLY);
      return;
    }
    m_model = mrd_dxl1_model(model_tmp);
    m_step = wheel_needs_torque() ? W_TORQUE : W_GOAL;
  }

  bool next(MrdHduartXfer &a_x) {
    size_t len_tmp = 0;
    size_t rx_len_tmp = 6;
    uint8_t data_tmp[2];
    switch (m_step) {
    case PING:
      len_tmp = mrd_ftc_pkt_make_ping(m_tx, id());
      break;
    case READ:
      len_tmp = mrd_ftc_pkt_make_read(m_tx, id(), m_reg.m_addr, m_reg.m_len);
      rx_len_tmp += m_reg.m_len;
      break;
    case WRITE: {
      const uint32_t raw_tmp = mrd_prm_encode(to_raw(), m_reg.m_sign);
      data_tmp[0] = raw_tmp & 0xFF;
      data_tmp[1] = m_reg.m_pair ? data_tmp[0] : uint8_t(raw_tmp >> 8);
      len_tmp = mrd_ftc_pkt_make_write(m_tx, id(), m_reg.m_addr, data_tmp, m_reg.m_pair ? 2 : m_reg.m_len);
      break;
    }
    case W_TORQUE:
      data_tmp[0] = 1;
      len_tmp = mrd_ftc_pkt_make_write(m_tx, id(), DXL1_REG_TORQUE_ENABLE, data_tmp, 1);
      break;
    case W_GOAL: {
      const long spd_tmp = constrain(lroundf(mrd_wheel_rpm(m_val) * m_ln->m_cw[m_ix] / m_model.m_rpm), -1023L, 1023L);
      const uint16_t raw_tmp = uint16_t(mrd_prm_encode(spd_tmp, PRM_BIT10));
      data_tmp[0] = raw_tmp & 0xFF;
      data_tmp[1] = raw_tmp >> 8;
      len_tmp = mrd_ftc_pkt_make_write(m_tx, id(), DXL1_REG_MOVING_SPEED, data_tmp, 2);
      break;
    }
    case W_READ:
      len_tmp = mrd_ftc_pkt_make_read(m_tx, id(), DXL1_REG_PRESENT_SPEED, 2);
      rx_len_tmp += 2;
      break;
    default:
      return false;
    }
    mrd_servo_xfer(a_x, m_ln->m_uart, m_tx, len_tmp, m_rx, rx_len_tmp);
    return true;
  }

  void complete(const MrdHduartXfer &a_x) {
    const bool ok_tmp = a_x.m_ok && mrd_ftc_reply_ck(m_rx, a_x.m_rx_len, id(), m_tx, a_x.m_uart);
    const bool err_tmp = ok_tmp && m_rx[4] != 0;
    if (!ok_tmp || err_tmp) {
      fail(ok_tmp, m_step >= W_TORQUE);
      return;
    }
    switch (m_step) {
    case PING:
      finish(1);
      break;
    case READ: {
      long raw_tmp = mrd_prm_decode(mrd_prm_le_get(&m_rx[5], m_reg.m_len), m_reg.m_len, m_reg.m_sign);
      if (m_current) {
        raw_tmp -= 2048; // 電流: 2048が0
      }
      finish(to_val(raw_tmp));
      break;
    }
    case WRITE:
      finish(m_val);
      break;
    case W_TORQUE:
      m_ln->m_st->m_torque[m_ix] = 1;
      m_step = W_GOAL;
      break;
    case W_GOAL:
      m_step = W_READ;
      break;
    case W_READ:
      finish(mrd_wheel_val(mrd_prm_decode(mrd_prm_le_get(&m_rx[5], 2), 2, PRM_BIT10) * m_model.m_rpm * m_ln->m_cw[m_ix]));
      break;
    default:
      break;
    }
  }

private:
  enum Step : uint8_t { PING = 1,
                        READ,
                        WRITE,
                        W_TORQUE,
                        W_GOAL,
                        W_READ };

  Dxl1Model m_model = {1024.0f, 300.0f, 0.111f, false};
  bool m_current = false;
  uint8_t m_tx[12];
  uint8_t m_rx[8];
};

/// @brief DYNAMIXEL Protocol 1.0 サーボ1系統分の1フレームの処理を, 1回ずつの送受信に分けて進める.
///        コマンド1のサーボは目標位置へ動かし, それ以外は脱力する(機種が分からないサーボには送らない). 現在位置を1台ずつ読み取ってm_tgtに格納する.
///        [1] 目標位置, [2] トルク, [3] 現在位置(機種が分からないサーボは機種番号) の順に送る.
class Dxl1LineStepper : public MrdParamLineStepper<Dxl1ParamOp> {
public:
  Dxl1LineStepper(const MrdServoLineRef &a_ln, const int *a_all_mount, int a_num)
      : MrdParamLineStepper<Dxl1ParamOp>(a_ln, a_all_mount, a_num) {}

  void skip_reads() override { m_skip_reads = true; }

protected:
  bool next_main(MrdHduartXfer &a_x) override {
    while (m_phase != DONE) {
      size_t len_tmp = 0;
      const uint8_t *tx_tmp = m_pkt.m_buf;
      m_reading = false;
      switch (m_phase) {
      case GOAL:
        // 送るサーボを選ぶ(トルクのパケットが m_torque を書き換える前に)
        mrd_servo_pick_sends(m_ln, m_send, m_num, SERVO_DXL1_SEND_PER_FRAME, [this](int a_ix) { return sendable(a_ix); });
        len_tmp = build_goal();
        m_phase = TORQUE;
        break;
      case TORQUE:
        len_tmp = build_torque();
        m_phase = READ;
        if (m_skip_reads) {
          mrd_servo_past_keep_all(m_ln, m_num);
          m_phase = DONE;
        } else { // 最大 SERVO_DXL1_READ_PER_FRAME 台. つながっていないサーボは MRD_SERVO_LOST_POLL_FRAMES フレームごと
          mrd_servo_pick_reads(m_ln, m_read, m_ln.m_st->m_read_cursor, m_num, max(SERVO_DXL1_READ_PER_FRAME, 1),
                               [](int) { return true; });
        }
        break;
      case READ:
        m_ix = mrd_servo_next_sel(m_read, m_ix, m_num);
        if (m_ix >= m_num) {
          m_phase = DONE;
          break;
        }
        if (!mrd_ftc_id_valid(m_ln.m_id[m_ix])) { // 範囲外のIDは送らず失敗にする
          mrd_servo_read_apply(m_ln, m_ix, false, 0.0f);
          break;
        }
        m_reading_model = (model(m_ix) == 0); // 機種が分からなければ, 現在位置の代わりに機種番号を読む
        len_tmp = mrd_ftc_pkt_make_read(m_tx, m_ln.m_id[m_ix], m_reading_model ? DXL1_REG_MODEL_NUMBER : DXL1_REG_PRESENT_POS, 2);
        tx_tmp = m_tx;
        m_reading = true;
        break;
      default:
        break;
      }
      if (len_tmp > 0) {
        mrd_servo_xfer(a_x, m_ln.m_uart, tx_tmp, len_tmp, m_rx, m_reading ? sizeof(m_rx) : 0);
        return true;
      }
    }
    return false;
  }

  void complete_main(const MrdHduartXfer &a_x) override {
    if (!m_reading) {
      return; // SyncWriteは応答なし
    }
    const bool valid_tmp = a_x.m_ok && mrd_ftc_reply_ck(m_rx, sizeof(m_rx), m_ln.m_id[m_ix], m_tx, a_x.m_uart);
    if (m_reading_model) {
      if (valid_tmp) {
        mrd_dxl1_line(m_ln.m_line).m_model[m_ix] = m_rx[5] | (m_rx[6] << 8);
        mrd_servo_past_keep(m_ln, m_ix); // 位置はまだ読んでいない
        m_ln.m_st->m_torque[m_ix] = -1;      // トルク状態は送っていないため不明にし, 次のフレームで送る
      } else {
        mrd_servo_read_apply(m_ln, m_ix, false, 0.0f);
      }
      return;
    }
    const Dxl1Model model_spec_tmp = mrd_dxl1_model(model(m_ix));
    mrd_servo_read_apply(m_ln, m_ix, valid_tmp,
                         valid_tmp ? mrd_dxl1_pos2deg(m_rx[5] | (m_rx[6] << 8), m_ln.m_trim[m_ix], m_ln.m_cw[m_ix], model_spec_tmp) : 0.0f);
  }

private:
  enum Phase : uint8_t { GOAL,
                         TORQUE,
                         READ,
                         DONE };

  /// @brief 目標位置のSyncWriteを作る(トルクONで機種が分かっていて, このフレームに送るサーボのみ).
  size_t build_goal() {
    return mrd_servo_goal_pkt(
        m_pkt, m_ln, m_num, DXL1_REG_GOAL_POS, 2, [this](int a_ix) { return m_send[a_ix]; },
        [this](int a_ix, uint8_t *a_slot) {
          const Dxl1Model model_spec_tmp = mrd_dxl1_model(model(a_ix));
          const uint16_t pos_tmp = uint16_t(mrd_dxl1_deg2pos(m_ln.m_tgt[a_ix], m_ln.m_trim[a_ix], m_ln.m_cw[a_ix], model_spec_tmp));
          a_slot[0] = pos_tmp & 0xFF;
          a_slot[1] = pos_tmp >> 8;
        });
  }

  /// @brief トルクのSyncWriteを作る. ON/OFFが変わったサーボと, 定期的な送り直しのフレームでは全サーボ.
  size_t build_torque() {
    return mrd_servo_torque_pkt(m_pkt, m_ln, m_num, DXL1_REG_TORQUE_ENABLE, [this](int a_ix) { return sendable(a_ix); });
  }

  /// @brief 目標位置とトルクを送れるか. 機種が分からないサーボと範囲外のIDには送らない.
  bool sendable(int a_ix) const { return model(a_ix) != 0 && mrd_ftc_id_valid(m_ln.m_id[a_ix]); }

  /// @brief スロットの機種番号(起動時か[3]で読んだもの. 0:分からない).
  uint16_t model(int a_ix) const { return mrd_dxl1_line(m_ln.m_line).m_model[a_ix]; }

  Phase m_phase = GOAL;
  int m_ix = -1;
  bool m_skip_reads = false; // このフレームは現在位置を読まないか(混在時の交互読み出し, マスターコマンド2)
  bool m_reading = false;
  bool m_reading_model = false; // 直前のREADが機種番号か
  bool m_send[MRD_SERVO_SLOTS]; // このフレームで目標位置を送るサーボ
  bool m_read[MRD_SERVO_SLOTS]; // このフレームで現在位置を読むサーボ
  FtcSyncPacket m_pkt;          // SyncWrite(パケット形式はFEETECHと同じ)
  uint8_t m_tx[8];
  uint8_t m_rx[8]; // READの応答(位置または機種番号, 2バイト)
};

#endif // __MERIDIAN_SERVO_DYNAMIXEL1_H__
