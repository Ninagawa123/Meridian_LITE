#ifndef __MERIDIAN_SERVO_FUTABA_RSxTTL_H__
#define __MERIDIAN_SERVO_FUTABA_RSxTTL_H__

#include "config.h"
#include "main.h"
#include "sv_base.h" // サーボ通信の土台と共通部品. 本ファイルは mrd_servo.h から読み込まれる

//==================================================================================================
//  FUTABA RS30x (TTLコマンド方式) プロトコル層 (半二重UART上で動作)
//==================================================================================================
//
// 対象はRS303MR, RS304MD 等のRS30x系TTLサーボ(メモリーマップは取扱説明書 Ver.1.18 による).
//
// 1フレームの処理
//   [1] トルク: ON/OFFが変わったサーボだけロングパケット(アドレス36, 1バイト).
//       サーボの保護機能(温度リミット, 不感帯での自動OFF)でトルクが切れても復帰できるよう,
//       MRD_SERVO_TORQUE_REFRESH_FRAMES ごとに全サーボへ送り直す.
//       RS30xはトルクOFF中に受けた目標位置を無視するため, 目標位置より先に送る.
//   [2] 目標位置: ロングパケット(アドレス30, 2バイト, 0.1deg単位). トルクONのサーボのみ.
//       1フレームに送るサーボ数は SERVO_FTB_SEND_PER_FRAME 台までとし, 超える場合は次のフレームで続きに送る
//       (送らないサーボは前の目標位置のまま). これからトルクONにするサーボは台数に数えず必ず送る.
//   [3] 現在位置: 各サーボに個別の読み出し要求(アドレス42, 2バイト).
//       1フレームに読むサーボ数は SERVO_FTB_READ_PER_FRAME 台までとし, 超える場合は次のフレームで続きを読む.
//   L/R系統は mrd_servo_lines_run で並行して進める(もう一方の系統が他のプロトコルでもよい).
//
// 通信時間の制約
//   通信速度は公式には最大460.8kbps(初期値115.2kbps). 公式資料にない691.2kbpsも設定できる.
//   サーボの返信は要求の受信から最短でも100us後.
//   460.8kbps, 15台の試算は [2] 53byte=1.15ms + [3] 1台あたり(要求8byte+応答10byte=0.39ms+100us+α)≒0.52ms.
//   15台すべてを毎フレーム読むと約9ms となり100Hzに収まらないため, SERVO_FTB_READ_PER_FRAME で台数を絞る
//   (既定の8台で約5.3ms. 15台なら各サーボの現在位置は2フレームに1回更新される).
//   目標位置は SERVO_FTB_SEND_PER_FRAME(既定15台)で絞らなければ毎フレーム全台に送る.
//
// 位置値は0.1deg単位の符号付き値で, 中央が0. 可動範囲は±150deg.

#ifndef SERVO_FTB_READ_PER_FRAME
#define SERVO_FTB_READ_PER_FRAME 8 // 1フレームに現在位置を読むサーボ数(config.h)
#endif
#ifndef SERVO_FTB_SEND_PER_FRAME
#define SERVO_FTB_SEND_PER_FRAME 15 // 1フレームに目標位置を送るサーボ数(config.h)
#endif

// パケット
#define FTB_HDR_CMD_0       0xFA // 命令パケットのヘッダ
#define FTB_HDR_CMD_1       0xAF
#define FTB_HDR_RET_0       0xFD // 返信パケットのヘッダ
#define FTB_HDR_RET_1       0xDF
#define FTB_FLG_RETURN_ADDR 0x0F // 指定アドレスから指定バイト数の返信を要求
#define FTB_FLG_RETURN_ACK  0x01 // ACK/NACKの返信を要求(書き込み)
#define FTB_FLG_WRITE_ROM   0x40 // フラッシュROMへの書き込み(アドレス4〜29を保存)
#define FTB_ADDR_SPECIAL    0xFF // 特殊命令のアドレス
#define FTB_ACK             0x07 // ACKの返信(1byte)
#define FTB_NACK            0x08 // NACKの返信(1byte)

// メモリーマップ
#define FTB_REG_RETURN_DELAY  7  // 返信ディレイ時間(100us + 50us x 値, ROM)
#define FTB_REG_GOAL_POS      30 // 目標位置(2バイト, 0.1deg)
#define FTB_REG_TORQUE_ENABLE 36 // トルクON(0:OFF, 1:ON, 2:ブレーキ)
#define FTB_REG_PRESENT_POS   42 // 現在位置(2バイト, 0.1deg)

#define FTB_TX_MAX      MRD_HDUART_TX_MAX // 1パケットの最大長
#define FTB_ID_MIN      1                 // IDの範囲(1-127). 範囲外のIDは送らない
#define FTB_ID_MAX      127               // (0はロングパケット, 255はブロードキャストのID)
#define FTB_POS_REPLY   10                // 現在位置(2バイト)の返信パケット長
#define FTB_POS_PER_DEG 10.0f
#define FTB_POS_LIMIT   1500.0f

//------------------------------------------------------------------------------------
//  パケットの生成と検証
//------------------------------------------------------------------------------------
//
// ショートパケット(1台): FA AF ID FLG ADR LEN CNT [DATA...] SUM
// ロングパケット(複数台): FA AF 00 00 ADR LEN CNT [VID DATA...]xCNT SUM   (LEN = 1 + DATA数)
// 返信パケット: FD DF ID FLG ADR LEN CNT DATA SUM   (LEN = DATA数, CNT = 1)
// SUM = ID から DATA の末尾までの XOR

/// @brief 送ってよいIDか(FUTABA RS30x は1-127).
inline bool mrd_ftb_id_valid(int a_id) { return a_id >= FTB_ID_MIN && a_id <= FTB_ID_MAX; }

/// @brief チェックサムを計算する(ID以降, SUMの手前まで).
/// @param a_pkt パケット.
/// @param a_len SUMを含むパケット長.
inline uint8_t mrd_ftb_cksm(const uint8_t *a_pkt, size_t a_len) {
  uint8_t sum_tmp = 0;
  for (size_t i = 2; i + 1 < a_len; i++) {
    sum_tmp ^= a_pkt[i];
  }
  return sum_tmp;
}

/// @brief 指定アドレスの返信を要求するショートパケットを作る.
/// @return パケット長(8).
size_t mrd_ftb_pkt_make_read(uint8_t *a_buf, uint8_t a_id, uint8_t a_addr, uint8_t a_len) {
  a_buf[0] = FTB_HDR_CMD_0;
  a_buf[1] = FTB_HDR_CMD_1;
  a_buf[2] = a_id;
  a_buf[3] = FTB_FLG_RETURN_ADDR;
  a_buf[4] = a_addr;
  a_buf[5] = a_len;
  a_buf[6] = 0; // 返信要求の専用パケットはCount=0
  a_buf[7] = mrd_ftb_cksm(a_buf, 8);
  return 8;
}

/// @brief 返信パケットのヘッダ, ID, アドレス, 長さ, チェックサムを検証する.
/// @param a_rx 受信データ.
/// @param a_rx_len 受信データ数(8 + データ数).
/// @param a_id 期待するID.
/// @param a_addr 期待するアドレス.
inline bool mrd_ftb_reply_ck(const uint8_t *a_rx, size_t a_rx_len, uint8_t a_id, uint8_t a_addr) {
  return a_rx[0] == FTB_HDR_RET_0 && a_rx[1] == FTB_HDR_RET_1 && a_rx[2] == a_id && a_rx[4] == a_addr &&
         a_rx[5] == a_rx_len - 8 && a_rx[6] == 1 && a_rx[a_rx_len - 1] == mrd_ftb_cksm(a_rx, a_rx_len);
}

/// @brief ロングパケットのヘッダとチェックサム(MrdServoMultiPacket の形式).
struct FtbLongFormat {
  static void start(uint8_t *a_buf, uint8_t a_addr, uint8_t a_data_len) {
    a_buf[0] = FTB_HDR_CMD_0;
    a_buf[1] = FTB_HDR_CMD_1;
    a_buf[2] = 0x00; // ロングパケットのIDとFlagsは0
    a_buf[3] = 0x00;
    a_buf[4] = a_addr;
    a_buf[5] = a_data_len + 1; // VID + DATA
  }
  /// @brief CNTとSUMを確定する.
  static void finish(uint8_t *a_buf, uint8_t a_cnt, uint8_t, size_t a_len) {
    a_buf[6] = a_cnt;
    a_buf[a_len - 1] = mrd_ftb_cksm(a_buf, a_len);
  }
};

/// @brief ロングパケットを組み立てる.
using FtbLongPacket = MrdServoMultiPacket<FtbLongFormat>;

/// @brief 位置値の尺度(0.1deg単位, 中央0, ±150deg).
static const MrdPosScale FTB_POS_SCALE = {FTB_POS_PER_DEG, 0.0f, -FTB_POS_LIMIT, FTB_POS_LIMIT};

/// @brief 角度(degree)をRS30xの位置値(0.1deg単位, ±1500)に変換する.
inline int mrd_ftb_deg2pos(float a_degree, float a_trim, int a_cw) {
  return mrd_servo_scale_deg2pos(a_degree, a_trim, a_cw, FTB_POS_SCALE);
}

/// @brief RS30xの位置値を角度(degree)に変換する.
inline float mrd_ftb_pos2deg(int a_pos, float a_trim, int a_cw) {
  return mrd_servo_scale_pos2deg(a_pos, a_trim, a_cw, FTB_POS_SCALE);
}

//------------------------------------------------------------------------------------
//  FUTABAサーボ1系統分のクラス
//------------------------------------------------------------------------------------

class FutabaHalfDuplexClass : public MrdServoLineClass {
public:
  /// @brief コンストラクタ.
  /// @param a_uart 使用する半二重UART.
  /// @param a_baud 通信速度bps(サーボの設定に合わせる. 初期値は115200).
  FutabaHalfDuplexClass(MrdHalfDuplexUart &a_uart, unsigned long a_baud) : MrdServoLineClass(a_uart, a_baud) {}

  /// @brief UARTを開始(8N1)し, 接続されたサーボの応答と返信ディレイ時間を確認する.
  /// @param a_line_name 表示用の系統名("L"など).
  /// @param a_mount 各サーボのマウント有無.
  /// @param a_id 各サーボのID.
  /// @param a_num サーボ数.
  /// @return UARTを開始できればtrue.
  bool begin(const char *a_line_name, const int *a_mount, const int *a_id, int a_num) {
    m_state.reset();
    if (!m_uart.begin(m_baud, SERIAL_8N1)) {
      return false;
    }
    // 通信速度の設定値 0x00〜0x0A. 0x0B(691200)は公式資料にないが設定できるため含める
    const unsigned long bauds_tmp[] = {9600, 14400, 19200, 28800, 38400, 57600, 76800, 115200, 153600, 230400, 460800, 691200};
    mrd_servo_baud_ck(a_line_name, "FUTABA", m_baud, bauds_tmp, sizeof(bauds_tmp) / sizeof(bauds_tmp[0]),
                      " bps is not a RS30x baud rate. Check SERVO_BAUDRATE_x (default 115200).");

    for (int i = 0; i < a_num && i < MRD_SERVO_SLOTS; i++) {
      if (!a_mount[i]) {
        continue;
      }
      // 範囲外のIDは送らない
      if (!mrd_servo_slot_print_id(a_line_name, "FUTABA", i, a_id[i], mrd_ftb_id_valid(a_id[i]), "invalid ID (1-127)")) {
        continue;
      }
      const uint8_t id_tmp = a_id[i];

      // 返信ディレイ時間はROM領域のため自動では書き換えない(0が最短の100us)
      uint8_t delay_tmp = 0;
      if (!mrd_servo_boot_try([&] { return read(id_tmp, FTB_REG_RETURN_DELAY, &delay_tmp, 1); })) {
        Serial.println("no response");
        continue;
      }
      Serial.print("return delay ");
      Serial.print(100 + delay_tmp * 50);
      Serial.print("us");
      if (delay_tmp != 0) {
        Serial.print(" (set 0 for 100us to speed up the bus)");
      }
      Serial.println();
    }
    return true;
  }

  /// @brief メモリーマップを読み出す(1回の送受信).
  /// @return 正しい返信を受信できればtrue.
  bool read(uint8_t a_id, uint8_t a_addr, uint8_t *a_data, uint8_t a_len) {
    uint8_t tx_tmp[8];
    uint8_t rx_tmp[8 + 16];
    const size_t rx_len_tmp = 8 + a_len;
    if (rx_len_tmp > sizeof(rx_tmp)) {
      return false;
    }
    mrd_ftb_pkt_make_read(tx_tmp, a_id, a_addr, a_len);
    if (!m_uart.xfer(tx_tmp, 8, rx_tmp, rx_len_tmp) || !mrd_ftb_reply_ck(rx_tmp, rx_len_tmp, a_id, a_addr)) {
      return false;
    }
    memcpy(a_data, &rx_tmp[7], a_len);
    return true;
  }
};

//==================================================================================================
//  FUTABAサーボの駆動処理
//==================================================================================================

/// @brief 系統のFUTABAサーボクラス.
inline FutabaHalfDuplexClass &mrd_ftb_line(UartLine a_line) { return (a_line == L) ? ftb_l : ftb_r; }

/// @brief 系統の参照を作る.
/// @param a_line 系統(L or R).
/// @param a_meridim Meridimデータの参照.
/// @param a_sv サーボパラメータ.
MrdServoLineRef mrd_ftb_line_ref(UartLine a_line, Meridim90Union &a_meridim, ServoParam &a_sv) {
  return mrd_servo_line_ref(a_line, FTBRSX, mrd_ftb_line(a_line).uart(), mrd_ftb_line(a_line).m_state, a_meridim, a_sv);
}

//------------------------------------------------------------------------------------
//  パラメータ系コマンド (番号と値の形式は tasks/servo_param_plan.md)
//------------------------------------------------------------------------------------

/// @brief パラメータ系コマンドの対応表. ROM領域(アドレス4〜29)は書いた時点で有効, 保存は35(ROM保存).
/// @param a_cmd コマンド.
/// @return レジスタの定義(m_len=0なら未対応).
MrdParamReg mrd_ftb_prm_reg(uint8_t a_cmd) {
  switch (a_cmd) {
  case 4:
  case 5:
    return mrd_prm_reg(FTB_REG_GOAL_POS, 2, a_cmd == 4, PRM_POS, 1.0f, PRM_SIGNED);
  case 6:
    return mrd_prm_reg(FTB_REG_PRESENT_POS, 2, false, PRM_POS, 1.0f, PRM_SIGNED);
  case 7:
    return mrd_prm_reg(52, 2, false); // 10mV = V x100
  case 10:
  case 11: // CW/CCWコンプライアンスマージン(0.1deg, 同じ値を書く)
    return mrd_prm_reg(24, 1, a_cmd == 11, PRM_SCALE, 10.0f, PRM_UNSIGNED, false, true);
  case 12:
  case 13:
    return mrd_prm_reg(8, 2, a_cmd == 13, PRM_POS_NATIVE, 1.0f, PRM_SIGNED);
  case 14:
  case 15:
    return mrd_prm_reg(10, 2, a_cmd == 15, PRM_POS_NATIVE, 1.0f, PRM_SIGNED);
  case 22: // 温度リミット(読み出しのみ)
    return mrd_prm_reg(14, 2, false, PRM_RAW, 1.0f, PRM_SIGNED);
  case 26: // 現在速度(deg/s)
    return mrd_prm_reg(46, 2, false, PRM_RAW, 1.0f, PRM_SIGNED);
  case 30:
  case 31:
    return mrd_prm_reg(35, 1, a_cmd == 31); // 最大トルク(%)
  case 32:
  case 33:
    return mrd_prm_reg(32, 2, a_cmd == 33, PRM_SCALE, 10.0f); // 10ms → ms
  case 36:
    return mrd_prm_reg(50, 2, false, PRM_RAW, 1.0f, PRM_SIGNED);
  case 37:
    return mrd_prm_reg(48, 2, false, PRM_RAW, 1.0f, PRM_SIGNED);
  case 38:
    return mrd_prm_reg(FTB_REG_TORQUE_ENABLE, 1, false, PRM_BOOL);
  case 54:
  case 55: // パンチ(0.01%)
    return mrd_prm_reg(28, 2, a_cmd == 55);
  case 56:
  case 57: // CW/CCWコンプライアンスマージン(0.1deg)
    return mrd_prm_reg(24, 1, a_cmd == 57, PRM_RAW, 1.0f, PRM_UNSIGNED, false, true);
  case 60:
  case 61: // CW/CCWコンプライアンススロープ(1deg)
    return mrd_prm_reg(26, 1, a_cmd == 61, PRM_RAW, 1.0f, PRM_UNSIGNED, false, true);
  case 70:
  case 71:
    return mrd_prm_reg(FTB_REG_RETURN_DELAY, 1, a_cmd == 71);
  default:
    return MrdParamReg();
  }
}

/// @brief FUTABAのパラメータ系コマンド1件分の処理(1回の送受信).
///        3は応答確認(アドレス0を読む), 35はROM保存(返信なし). 読み出しはアドレス指定の返信要求,
///        書き込みはACKの返信(1byte)を要求するショートパケット. 書き込みの結果はACKなら受け取ったVAL, NACKならサーボのエラー.
class FtbParamOp : public MrdParamOpBase {
public:
  void begin(const MrdServoLineRef &a_ln, int a_ix, uint8_t a_cmd, int16_t a_val) {
    tgt(a_ln, a_ix, a_val);
    m_scale = FTB_POS_SCALE;
    if (a_cmd == 3) {
      m_reg = mrd_prm_reg(0, 2, false); // モデル番号を読んで応答を確認する
      m_ping = true;
      return;
    }
    if (a_cmd == 35) {
      m_save = true;
      return;
    }
    adopt_reg(mrd_ftb_prm_reg(a_cmd));
  }

  bool next(MrdHduartXfer &a_x) {
    if (finished()) {
      return false;
    }
    if (m_save) {
      m_tx[0] = FTB_HDR_CMD_0;
      m_tx[1] = FTB_HDR_CMD_1;
      m_tx[2] = id();
      m_tx[3] = FTB_FLG_WRITE_ROM;
      m_tx[4] = FTB_ADDR_SPECIAL;
      m_tx[5] = 0;
      m_tx[6] = 0;
      m_tx[7] = mrd_ftb_cksm(m_tx, 8);
      mrd_servo_xfer(a_x, m_ln->m_uart, m_tx, 8, m_rx, 0);
      return true;
    }
    if (!m_reg.m_write) {
      mrd_servo_xfer(a_x, m_ln->m_uart, m_tx, mrd_ftb_pkt_make_read(m_tx, id(), m_reg.m_addr, m_reg.m_len), m_rx, 8 + m_reg.m_len);
      return true;
    }
    const uint8_t len_tmp = m_reg.m_pair ? 2 : m_reg.m_len;
    const uint32_t raw_tmp = mrd_prm_encode(to_raw(), m_reg.m_sign);
    m_tx[0] = FTB_HDR_CMD_0;
    m_tx[1] = FTB_HDR_CMD_1;
    m_tx[2] = id();
    m_tx[3] = FTB_FLG_RETURN_ACK;
    m_tx[4] = m_reg.m_addr;
    m_tx[5] = len_tmp;
    m_tx[6] = 1;
    mrd_prm_le_put(&m_tx[7], raw_tmp, m_reg.m_len);
    if (m_reg.m_pair) {
      m_tx[8] = m_tx[7]; // 続くアドレスにも同じ値
    }
    m_tx[7 + len_tmp] = mrd_ftb_cksm(m_tx, 8 + len_tmp);
    mrd_servo_xfer(a_x, m_ln->m_uart, m_tx, 8 + len_tmp, m_rx, FTB_ACK_REPLY);
    return true;
  }

  void complete(const MrdHduartXfer &a_x) {
    if (m_save) {
      finish(1); // 返信なし
      return;
    }
    if (!m_reg.m_write) {
      if (!a_x.m_ok || !mrd_ftb_reply_ck(m_rx, a_x.m_rx_len, id(), m_reg.m_addr)) {
        finish(MRD_PRM_NO_REPLY);
      } else {
        finish(m_ping ? 1 : to_val(mrd_prm_decode(mrd_prm_le_get(&m_rx[7], m_reg.m_len), m_reg.m_len, m_reg.m_sign)));
      }
      return;
    }
    // ACK/NACKの返信は1byte(07hがACK, 08hがNACK). RS303MR/RS304MD 取扱説明書 4章 Flag の Bit3〜0 を参照
    if (a_x.m_ok && m_rx[0] == FTB_ACK) {
      finish(m_val);
    } else {
      finish((a_x.m_ok && m_rx[0] == FTB_NACK) ? int16_t(MRD_PRM_SERVO_ERR) : int16_t(MRD_PRM_NO_REPLY));
    }
  }

private:
  static constexpr size_t FTB_ACK_REPLY = 1; // ACK/NACKの返信の長さ(1byte)

  bool m_ping = false;
  bool m_save = false;
  uint8_t m_tx[12];
  uint8_t m_rx[10];
};

/// @brief FUTABAサーボ1系統分の1フレームの処理を, 1回ずつの送受信に分けて進める.
///        コマンド1のサーボは目標位置へ動かし, それ以外は脱力する. 現在位置を読み取って m_tgt に格納する
///        (このフレームで読まないサーボは前回の値).
///        [1] トルク, [2] 目標位置, [3] 最大 SERVO_FTB_READ_PER_FRAME 台の現在位置 の順に送る.
class FtbLineStepper : public MrdParamLineStepper<FtbParamOp> {
public:
  /// @param a_ln 系統の参照.
  /// @param a_all_mount パラメータ系コマンドのスロットを除かないマウント状態(パラメータ系コマンドの実行用).
  /// @param a_num 処理するサーボ数.
  FtbLineStepper(const MrdServoLineRef &a_ln, const int *a_all_mount, int a_num)
      : MrdParamLineStepper<FtbParamOp>(a_ln, a_all_mount, a_num) {}

  void skip_reads() override { m_skip_reads = true; }

protected:
  bool next_main(MrdHduartXfer &a_x) override {
    while (m_phase != DONE) {
      size_t len_tmp = 0;
      const uint8_t *tx_tmp = m_pkt.m_buf;
      m_reading = false;
      switch (m_phase) {
      case TORQUE:
        select_sends(); // トルクのパケットが m_torque を書き換える前に選ぶ
        len_tmp = build_torque();
        m_phase = GOAL;
        break;
      case GOAL:
        len_tmp = build_goal();
        m_phase = READ;
        select_reads();
        break;
      case READ:
        do {
          m_ix++;
        } while (m_ix < m_num && !m_read[m_ix]);
        if (m_ix >= m_num) {
          m_phase = DONE;
          break;
        }
        if (!mrd_ftb_id_valid(m_ln.m_id[m_ix])) { // 範囲外のIDは送らず, 失敗とする
          mrd_servo_read_apply(m_ln, m_ix, false, 0.0f);
          break;
        }
        len_tmp = mrd_ftb_pkt_make_read(m_tx, m_ln.m_id[m_ix], FTB_REG_PRESENT_POS, 2);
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
      return; // ロングパケットは返信なし
    }
    const bool valid_tmp = a_x.m_ok && mrd_ftb_reply_ck(m_rx, sizeof(m_rx), m_ln.m_id[m_ix], FTB_REG_PRESENT_POS);
    const int pos_tmp = int16_t(m_rx[7] | (m_rx[8] << 8));
    mrd_servo_read_apply(m_ln, m_ix, valid_tmp, valid_tmp ? mrd_ftb_pos2deg(pos_tmp, m_ln.m_trim[m_ix], m_ln.m_cw[m_ix]) : 0.0f);
  }

private:
  enum Phase : uint8_t { TORQUE,
                         GOAL,
                         READ,
                         DONE };

  /// @brief トルクのロングパケットを作る. ON/OFFが変わったサーボと, 定期的な送り直しのフレームでは全サーボ.
  size_t build_torque() {
    return mrd_servo_torque_pkt(m_pkt, m_ln, m_num, FTB_REG_TORQUE_ENABLE,
                                [this](int a_ix) { return mrd_ftb_id_valid(m_ln.m_id[a_ix]); });
  }

  /// @brief 目標位置のロングパケットを作る(トルクONで, このフレームに送るサーボのみ).
  size_t build_goal() {
    return mrd_servo_goal_pkt(
        m_pkt, m_ln, m_num, FTB_REG_GOAL_POS, 2, [this](int a_ix) { return m_send[a_ix]; },
        [this](int a_ix, uint8_t *a_slot) {
          const uint16_t pos_tmp = uint16_t(int16_t(mrd_ftb_deg2pos(m_ln.m_tgt[a_ix], m_ln.m_trim[a_ix], m_ln.m_cw[a_ix])));
          a_slot[0] = pos_tmp & 0xFF;
          a_slot[1] = pos_tmp >> 8;
        });
  }

  /// @brief このフレームで目標位置を送るサーボを, 前回の続きから最大 SERVO_FTB_SEND_PER_FRAME 台選ぶ.
  ///        これからトルクONにするサーボは台数に数えず必ず選ぶ. 範囲外のIDは選ばない.
  void select_sends() {
    mrd_servo_pick_sends(m_ln, m_send, m_num, SERVO_FTB_SEND_PER_FRAME,
                         [this](int a_ix) { return mrd_ftb_id_valid(m_ln.m_id[a_ix]); });
  }

  /// @brief このフレームで現在位置を読むサーボを, 前回の続きから最大 SERVO_FTB_READ_PER_FRAME 台選ぶ.
  ///        読まないサーボは前回の値にする. 読まないフレーム(skip_reads)は1台も読まず, 順番も進めない.
  ///        このフレームに問い合わせない通信不能のサーボ(MrdServoLineRef::read_due)は読まず,
  ///        SERVO_FTB_READ_PER_FRAME の台数にも数えない.
  void select_reads() {
    mrd_servo_pick_reads(m_ln, m_read, m_ln.m_st->m_read_cursor, m_num,
                         m_skip_reads ? 0 : max(SERVO_FTB_READ_PER_FRAME, 1), [](int) { return true; });
  }

  Phase m_phase = TORQUE;
  int m_ix = -1;                // 現在位置を読んでいるサーボのインデックス
  bool m_skip_reads = false;    // このフレームは現在位置を読まないか(skip_reads(). マスターコマンド2)
  bool m_reading = false;       // 直前に準備したのが読み出しか
  bool m_read[MRD_SERVO_SLOTS]; // このフレームで現在位置を読むサーボ
  bool m_send[MRD_SERVO_SLOTS]; // このフレームで目標位置を送るサーボ
  FtbLongPacket m_pkt;          // ロングパケット
  uint8_t m_tx[8];              // 読み出し要求パケット
  uint8_t m_rx[FTB_POS_REPLY];  // 返信(位置2バイト)
};

#endif // __MERIDIAN_SERVO_FUTABA_RSxTTL_H__
