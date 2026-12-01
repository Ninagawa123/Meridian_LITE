#ifndef __MERIDIAN_SERVO_DYNAMIXEL2_H__
#define __MERIDIAN_SERVO_DYNAMIXEL2_H__

#include "config.h"
#include "main.h"
#include "sv_base.h" // サーボ通信の土台と共通部品. 本ファイルは mrd_servo.h から読み込まれる

//==================================================================================================
//  DYNAMIXEL Protocol 2.0 プロトコル層 (半二重UART上で動作)
//==================================================================================================
//
// 対象: Xシリーズ(XL330, XL430, XC430, XM430, XH430, XM540等)およびProtocol 2.0のMXシリーズ.
//       制御テーブルが異なる機種(XL-320, PRO/Pシリーズ)には対応しない.
//
// 1フレームの処理 (1系統15台を100Hzで動かすための構成):
//   [1] 目標位置: SyncWrite(0x83, アドレス116, 4バイト). トルクONのサーボのみ.
//   [2] トルク: ON/OFFが変わったサーボだけSyncWrite(アドレス64, 1バイト).
//       サーボの保護機能等でトルクが切れても復帰できるよう, MRD_SERVO_TORQUE_REFRESH_FRAMES ごとに全サーボへ送り直す.
//       ただしハードウェアエラー(過負荷等)でトルクが切れた場合は, サーボの電源を入れ直すまで復帰しない.
//   [3] 現在位置: SyncRead(0x82, アドレス132, 4バイト)で全サーボを1回の要求で読む. 各サーボがID順に続けて応答する.
//   [4] 前のフレームで読めなかったサーボは[3]から外し, 1フレームに1台ずつ個別のREADで確認する.
//       SyncReadで途中のサーボが応答しないときの後続の動きは仕様に記載がないため, 応答しないサーボは外しておく.
//   1フレームに目標位置を送るサーボ数は SERVO_DXL2_SEND_PER_FRAME 台, [3]で読むサーボ数は SERVO_DXL2_READ_PER_FRAME 台
//   までとし, 超える場合は次のフレームで続きを処理する(送らないサーボは前の目標位置のまま, 読まないサーボは前回の値).
//   これからトルクONにするサーボは台数に数えず必ず目標位置を送る. [4]の1台は台数に数えない.
//   L/R系統は mrd_servo_lines_run で並行して進める(もう一方の系統が他のプロトコルでもよい).
//   1Mbps, 15台の試算: [1] 89byte=0.89ms + [3] 要求29byte+応答15x15byte=2.54ms. 合計約3.5ms/フレーム.
//   サーボの応答遅延時間(アドレス9, 初期値250=500us)が0でないとSyncReadが1台あたり最大500us遅れるため,
//   起動時に0にする(SERVO_DXL_FIX_RETURN_DELAY). 通信速度の初期値は57600bpsなので, 事前に
//   DYNAMIXEL Wizard等で1Mbps以上(ESP32は4.5Mbpsまで設定可)に変えておく.
//
// 位置値は0-4095が360deg, 中央2048を0degとする.

#ifndef SERVO_DXL2_READ_PER_FRAME
#define SERVO_DXL2_READ_PER_FRAME 15 // 1フレームにSyncReadで現在位置を読むサーボ数(config.h)
#endif
#ifndef SERVO_DXL2_SEND_PER_FRAME
#define SERVO_DXL2_SEND_PER_FRAME 15 // 1フレームに目標位置を送るサーボ数(config.h)
#endif

// パケット
#define DXL2_ID_BROADCAST    0xFE // ブロードキャストID
#define DXL2_ID_MAX          252  // IDの最大値(0-252). 範囲外のIDは送らない(254はブロードキャスト)
#define DXL2_INST_PING       0x01 // 応答確認(モデル番号を返す)
#define DXL2_INST_READ       0x02 // 読み出し
#define DXL2_INST_WRITE      0x03 // 書き込み
#define DXL2_INST_SYNC_READ  0x82 // 一斉読み出し(各サーボがID順に応答)
#define DXL2_INST_SYNC_WRITE 0x83 // 一斉書き込み(応答なし)
#define DXL2_INST_STATUS     0x55 // 応答パケットの命令欄

// レジスタアドレス (Xシリーズ制御テーブル)
#define DXL2_REG_RETURN_DELAY     9   // 応答遅延時間(単位2us, EEPROM. トルクOFF時のみ書き込める)
#define DXL2_REG_OPERATING_MODE   11  // 動作モード(3:位置制御, 4:拡張位置制御, 5:電流制限付き位置制御)
#define DXL2_REG_TORQUE_ENABLE    64  // トルクON/OFF
#define DXL2_REG_HW_ERROR         70  // ハードウェアエラーの内容(応答のエラー欄のアラートビットが立っている場合)
#define DXL2_REG_PROFILE_ACC      108 // 加速度プロファイル(4バイト, 0:制限なし)
#define DXL2_REG_PROFILE_VEL      112 // 速度プロファイル(4バイト, 0:制限なし)
#define DXL2_REG_GOAL_VELOCITY    104 // 目標速度(4バイト, 0.229rpm. 速度制御モード)
#define DXL2_REG_PRESENT_VELOCITY 128 // 現在速度(4バイト, 0.229rpm)
#define DXL2_REG_GOAL_POS         116 // 目標位置(4バイト)
#define DXL2_REG_PRESENT_POS      132 // 現在位置(4バイト)

#define DXL2_TX_MAX     MRD_HDUART_TX_MAX // 1パケットの最大長
#define DXL2_STATUS_MIN 11                // データなしの応答パケット長
#define DXL2_POS_REPLY  15                // 現在位置(4バイト)の応答パケット長
#define DXL2_POS_RES    4096.0f
#define DXL2_POS_RANGE  360.0f
#define DXL2_VEL_RPM    0.229f // 速度の単位(rpm)

//------------------------------------------------------------------------------------
//  パケットの生成と検証
//------------------------------------------------------------------------------------
//
// 命令パケット: FF FF FD 00 ID LEN_L LEN_H INST [PARAM...] CRC_L CRC_H   (LEN = PARAM数 + 3)
// 応答パケット: FF FF FD 00 ID LEN_L LEN_H 0x55 ERR [DATA...] CRC_L CRC_H (LEN = DATA数 + 4)
// INST以降に FF FF FD が現れた場合は直後に FD を挿入する(バイトスタッフィング). CRCは挿入後のパケットで計算する.
// CRC: CRC-16(多項式0x8005, 初期値0, 反転なし). 先頭からCRCの手前まで.

/// @brief 送ってよいIDか(DYNAMIXEL 2.0は0-252).
inline bool mrd_dxl2_id_valid(int a_id) { return a_id >= 0 && a_id <= DXL2_ID_MAX; }

/// @brief CRCを計算する.
/// @param a_pkt パケット.
/// @param a_len CRCの手前までのバイト数.
inline uint16_t mrd_dxl2_crc16(const uint8_t *a_pkt, size_t a_len) { return mrd_servo_crc16(a_pkt, a_len, 0x8005); }

/// @brief 命令パケットを組み立てる.
///        start(ID, 命令) の後に put8/put16/put32 で引数を足し, finish() で仕上げる.
struct Dxl2Packet {
  uint8_t m_buf[DXL2_TX_MAX]; // 完成したパケット
  size_t m_len = 0;           // finish()後のパケット長(0:組み立て失敗)

  void start(uint8_t a_id, uint8_t a_inst) {
    m_id = a_id;
    m_raw[0] = a_inst;
    m_raw_len = 1;
    m_over = false;
    m_len = 0;
  }

  void put8(uint8_t a_val) {
    if (m_raw_len >= sizeof(m_raw)) {
      m_over = true;
      return;
    }
    m_raw[m_raw_len++] = a_val;
  }
  void put16(uint16_t a_val) {
    put8(a_val & 0xFF);
    put8(a_val >> 8);
  }
  void put32(uint32_t a_val) {
    put16(a_val & 0xFFFF);
    put16(a_val >> 16);
  }

  /// @brief バイトスタッフィング, LEN, CRCを確定する.
  /// @return パケット長. バッファに入りきらなければ0.
  size_t finish() {
    m_len = 0;
    if (m_over) {
      return 0;
    }
    m_buf[0] = 0xFF;
    m_buf[1] = 0xFF;
    m_buf[2] = 0xFD;
    m_buf[3] = 0x00;
    m_buf[4] = m_id;
    size_t pos_tmp = 7;
    for (size_t i = 0; i < m_raw_len; i++) {
      if (pos_tmp + 2 + 2 > sizeof(m_buf)) { // 挿入1バイトとCRC2バイトの余裕
        return 0;
      }
      m_buf[pos_tmp++] = m_raw[i];
      if (pos_tmp - 7 >= 3 && m_buf[pos_tmp - 3] == 0xFF && m_buf[pos_tmp - 2] == 0xFF && m_buf[pos_tmp - 1] == 0xFD) {
        m_buf[pos_tmp++] = 0xFD;
      }
    }
    const uint16_t pkt_len_tmp = pos_tmp - 7 + 2;
    m_buf[5] = pkt_len_tmp & 0xFF;
    m_buf[6] = pkt_len_tmp >> 8;
    const uint16_t crc_tmp = mrd_dxl2_crc16(m_buf, pos_tmp);
    m_buf[pos_tmp++] = crc_tmp & 0xFF;
    m_buf[pos_tmp++] = crc_tmp >> 8;
    m_len = pos_tmp;
    return m_len;
  }

private:
  uint8_t m_raw[DXL2_TX_MAX]; // INSTとPARAM(スタッフィング前)
  size_t m_raw_len = 0;
  uint8_t m_id = 0;
  bool m_over = false;
};

/// @brief 応答パケットのヘッダ, ID, 長さ, 命令欄, CRCを検証し, エラー番号(bit7のアラートを除く)を取り出す.
///        エラー番号が0でなくても, 形式が正しければtrueを返す(書き込みの拒否などを区別するため).
/// @param a_rx 受信データ.
/// @param a_rx_len 受信データ数(11 + データ数).
/// @param a_id 期待するID.
/// @param a_err エラー番号の格納先.
inline bool mrd_dxl2_status_ck_err(const uint8_t *a_rx, size_t a_rx_len, uint8_t a_id, uint8_t &a_err) {
  if (a_rx_len < DXL2_STATUS_MIN) {
    return false;
  }
  const size_t len_tmp = a_rx[5] | (a_rx[6] << 8);
  const uint16_t crc_tmp = a_rx[a_rx_len - 2] | (a_rx[a_rx_len - 1] << 8);
  a_err = a_rx[8] & 0x7F;
  return a_rx[0] == 0xFF && a_rx[1] == 0xFF && a_rx[2] == 0xFD && a_rx[3] == 0x00 && a_rx[4] == a_id &&
         len_tmp == a_rx_len - 7 && a_rx[7] == DXL2_INST_STATUS && crc_tmp == mrd_dxl2_crc16(a_rx, a_rx_len - 2);
}

/// @brief 受信データに挿入(FF FF FD FD)があるか. ヘッダは FF FF FD 00 なので見分けられる.
inline bool mrd_dxl2_rx_stuffed(const uint8_t *a_rx, size_t a_got) {
  bool stuffed_tmp = false;
  for (size_t i = 3; i + 3 < a_got; i++) {
    if (a_rx[i] == 0xFF && a_rx[i + 1] == 0xFF && a_rx[i + 2] == 0xFD && a_rx[i + 3] == 0xFD) {
      stuffed_tmp = true;
    }
  }
  return stuffed_tmp;
}

/// @brief パケットの LEN(挿入後の長さ)をたどり, 最後に見つけたパケットの終わりの位置を返す(なければ0).
inline size_t mrd_dxl2_rx_last_end(const uint8_t *a_rx, size_t a_got) {
  size_t pos_tmp = 0;
  size_t end_tmp = 0; // 最後に見つけたパケットの終わり
  while (pos_tmp + 7 <= a_got) {
    if (a_rx[pos_tmp] == 0xFF && a_rx[pos_tmp + 1] == 0xFF && a_rx[pos_tmp + 2] == 0xFD && a_rx[pos_tmp + 3] == 0x00) {
      end_tmp = pos_tmp + 7 + (a_rx[pos_tmp + 5] | (a_rx[pos_tmp + 6] << 8));
      pos_tmp = end_tmp;
    } else {
      pos_tmp++;
    }
  }
  return end_tmp;
}

/// @brief CRC(挿入後の形で計算)が正しいパケットから FD を取り除き, LEN と CRC を計算し直す.
/// @return 取り除いた後のバイト数.
inline size_t mrd_dxl2_rx_strip(uint8_t *a_rx, size_t a_got) {
  size_t pos_tmp = 0;
  while (pos_tmp + DXL2_STATUS_MIN <= a_got) {
    const uint8_t *p_tmp = &a_rx[pos_tmp];
    const size_t len_tmp = 7 + (p_tmp[5] | (p_tmp[6] << 8)); // パケット全体の長さ
    if (!(p_tmp[0] == 0xFF && p_tmp[1] == 0xFF && p_tmp[2] == 0xFD && p_tmp[3] == 0x00) || len_tmp < DXL2_STATUS_MIN ||
        pos_tmp + len_tmp > a_got ||
        mrd_dxl2_crc16(p_tmp, len_tmp - 2) != (p_tmp[len_tmp - 2] | (p_tmp[len_tmp - 1] << 8))) {
      pos_tmp++; // パケットの先頭ではない
      continue;
    }
    uint8_t *q_tmp = &a_rx[pos_tmp];
    size_t new_len_tmp = len_tmp;
    for (size_t i = 7; i + 3 < new_len_tmp - 2; i++) { // 挿入されるのは INST からCRCの手前まで
      if (q_tmp[i] == 0xFF && q_tmp[i + 1] == 0xFF && q_tmp[i + 2] == 0xFD && q_tmp[i + 3] == 0xFD) {
        memmove(&q_tmp[i + 3], &q_tmp[i + 4], a_got - (pos_tmp + i + 4)); // 後ろのパケットも詰める
        new_len_tmp--;
        a_got--;
      }
    }
    if (new_len_tmp != len_tmp) {
      q_tmp[5] = uint8_t(new_len_tmp - 7);
      q_tmp[6] = uint8_t((new_len_tmp - 7) >> 8);
      const uint16_t crc_tmp = mrd_dxl2_crc16(q_tmp, new_len_tmp - 2); // 取り除いた後の形で検証できるように
      q_tmp[new_len_tmp - 2] = uint8_t(crc_tmp);
      q_tmp[new_len_tmp - 1] = uint8_t(crc_tmp >> 8);
    }
    pos_tmp += new_len_tmp;
  }
  return a_got;
}

/// @brief 受信した応答(複数のパケットが続いてもよい)からバイトスタッフィングを取り除く.
///        サーボは ERR やDATAに FF FF FD が現れると直後に FD を挿入するので, 応答はその分長くなる
///        (例: 現在位置が -131073 = FF FF FD FF のとき). 挿入があれば足りないバイトを続けて受信し,
///        FD を取り除いて LEN と CRC を元の長さで計算し直す.
/// @param a_uart 受信したUART(足りないバイトの受信に使う).
/// @param a_rx 受信データ. 挿入の分だけ余裕(a_cap)が必要.
/// @param a_got 受信できたバイト数.
/// @param a_cap a_rx の大きさ.
/// @return 取り除いた後のバイト数(挿入がなければ a_got のまま).
size_t mrd_dxl2_rx_unstuff(MrdHalfDuplexUart &a_uart, uint8_t *a_rx, size_t a_got, size_t a_cap) {
  if (!mrd_dxl2_rx_stuffed(a_rx, a_got)) {
    return a_got;
  }
  const size_t end_tmp = mrd_dxl2_rx_last_end(a_rx, a_got);
  if (end_tmp > a_got && end_tmp <= a_cap) { // 最後のパケットに足りないバイトを受信する
    a_got += a_uart.recv_more(&a_rx[a_got], end_tmp - a_got);
  }
  return mrd_dxl2_rx_strip(a_rx, a_got);
}

/// @brief 応答パケットを検証する(形式が正しく, エラー番号が0ならtrue).
///        bit7のアラート(ハードウェアエラー発生中)はデータが有効なので許す.
inline bool mrd_dxl2_status_ck(const uint8_t *a_rx, size_t a_rx_len, uint8_t a_id) {
  uint8_t err_tmp = 0;
  return mrd_dxl2_status_ck_err(a_rx, a_rx_len, a_id, err_tmp) && err_tmp == 0;
}

/// @brief 4バイト値(LE, 符号付き)を読み取る.
inline int32_t mrd_dxl2_i32_get(const uint8_t *a_buf) { return int32_t(mrd_prm_le_get(a_buf, 4)); }

/// @brief 位置値の尺度: 0-4095が360deg, 中央2048が0deg.
static const MrdPosScale DXL2_POS_SCALE = {DXL2_POS_RES / DXL2_POS_RANGE, DXL2_POS_RES * 0.5f, 0.0f, DXL2_POS_RES - 1.0f};

/// @brief 角度(degree)をDYNAMIXELの位置値(0-4095)に変換する.
inline int mrd_dxl2_deg2pos(float a_degree, float a_trim, int a_cw) {
  return mrd_servo_scale_deg2pos(a_degree, a_trim, a_cw, DXL2_POS_SCALE);
}

/// @brief DYNAMIXELの位置値を角度(degree)に変換する.
inline float mrd_dxl2_pos2deg(int32_t a_pos, float a_trim, int a_cw) {
  return mrd_servo_scale_pos2deg(a_pos, a_trim, a_cw, DXL2_POS_SCALE);
}

//------------------------------------------------------------------------------------
//  DYNAMIXELサーボ1系統分のクラス
//------------------------------------------------------------------------------------

class Dynamixel2HalfDuplexClass : public MrdServoLineClass {
public:
  /// @brief コンストラクタ.
  /// @param a_uart 使用する半二重UART.
  /// @param a_baud 通信速度bps(サーボの設定に合わせる. Xシリーズの初期値は57600).
  Dynamixel2HalfDuplexClass(MrdHalfDuplexUart &a_uart, unsigned long a_baud) : MrdServoLineClass(a_uart, a_baud) {}

  /// @brief UARTを開始(8N1)し, 接続されたサーボの確認と初期設定を行う.
  /// @param a_line_name 表示用の系統名("L"など).
  /// @param a_mount 各サーボのマウント有無.
  /// @param a_id 各サーボのID.
  /// @param a_num サーボ数.
  /// @return UARTを開始できればtrue.
  bool begin(const char *a_line_name, const int *a_mount, const int *a_id, int a_num) {
    m_state.reset();
    memset(m_model, 0, sizeof(m_model));
    if (!m_uart.begin(m_baud, SERIAL_8N1)) {
      return false;
    }
    const unsigned long bauds_tmp[] = {9600, 57600, 115200, 1000000, 2000000, 3000000, 4000000, 4500000};
    mrd_servo_baud_ck(a_line_name, "DXL2", m_baud, bauds_tmp, sizeof(bauds_tmp) / sizeof(bauds_tmp[0]),
                      " bps is not a DYNAMIXEL X baud rate. Check SERVO_BAUDRATE_x.");

    // 加速度・速度プロファイルを0(制限なし)にする. 15台分を1パケットにすると最大長を超えるため2つに分ける
    Dxl2Packet acc_tmp;
    Dxl2Packet vel_tmp;
    acc_tmp.start(DXL2_ID_BROADCAST, DXL2_INST_SYNC_WRITE);
    acc_tmp.put16(DXL2_REG_PROFILE_ACC);
    acc_tmp.put16(4);
    vel_tmp.start(DXL2_ID_BROADCAST, DXL2_INST_SYNC_WRITE);
    vel_tmp.put16(DXL2_REG_PROFILE_VEL);
    vel_tmp.put16(4);
    int profile_num_tmp = 0;

    for (int i = 0; i < a_num && i < MRD_SERVO_SLOTS; i++) {
      if (!a_mount[i]) {
        continue;
      }
      // 範囲外のIDは送らない(254はブロードキャストになる)
      if (!mrd_servo_slot_print_id(a_line_name, "DXL2", i, a_id[i], mrd_dxl2_id_valid(a_id[i]), "invalid ID (0-252)")) {
        continue;
      }
      const uint8_t id_tmp = a_id[i];

      if (!begin_servo(i, id_tmp)) {
        continue;
      }

      acc_tmp.put8(id_tmp);
      acc_tmp.put32(0);
      vel_tmp.put8(id_tmp);
      vel_tmp.put32(0);
      profile_num_tmp++;
    }

    if (profile_num_tmp > 0 && acc_tmp.finish() > 0 && vel_tmp.finish() > 0) {
      m_uart.xfer(acc_tmp.m_buf, acc_tmp.m_len, nullptr, 0);
      m_uart.xfer(vel_tmp.m_buf, vel_tmp.m_len, nullptr, 0);
    }
    return true;
  }

  /// @brief 命令を送って応答を受信し, バイトスタッフィングを取り除く(mrd_dxl2_rx_unstuff).
  /// @return 取り除いた後に a_rx_len バイトの応答があればtrue.
  bool xfer_reply(const Dxl2Packet &a_pkt, uint8_t *a_rx, size_t a_rx_len, size_t a_cap) {
    if (!m_uart.xfer(a_pkt.m_buf, a_pkt.m_len, a_rx, a_rx_len)) {
      return false; // 挿入があっても応答は長くなるだけなので, 足りなければ失敗
    }
    return mrd_dxl2_rx_unstuff(m_uart, a_rx, a_rx_len, a_cap) == a_rx_len;
  }

  /// @brief PINGでサーボの応答を確認する.
  /// @param a_id ID.
  /// @param a_model モデル番号の格納先.
  /// @return 正しい応答を受信できればtrue.
  bool ping(uint8_t a_id, uint16_t &a_model) {
    Dxl2Packet pkt_tmp;
    pkt_tmp.start(a_id, DXL2_INST_PING);
    uint8_t rx_tmp[DXL2_STATUS_MIN + 3 + 1]; // +1: バイトスタッフィング
    const size_t rx_len_tmp = DXL2_STATUS_MIN + 3;
    if (pkt_tmp.finish() == 0 || !xfer_reply(pkt_tmp, rx_tmp, rx_len_tmp, sizeof(rx_tmp)) ||
        !mrd_dxl2_status_ck(rx_tmp, rx_len_tmp, a_id)) {
      return false;
    }
    a_model = rx_tmp[9] | (rx_tmp[10] << 8);
    m_alert = (rx_tmp[8] & 0x80) != 0;
    return true;
  }

  /// @brief レジスタを読み出す(1回の送受信).
  /// @return 正しい応答を受信できればtrue.
  bool read(uint8_t a_id, uint16_t a_addr, uint8_t *a_data, uint8_t a_len) {
    Dxl2Packet pkt_tmp;
    pkt_tmp.start(a_id, DXL2_INST_READ);
    pkt_tmp.put16(a_addr);
    pkt_tmp.put16(a_len);
    uint8_t rx_tmp[DXL2_STATUS_MIN + 16];
    const size_t rx_len_tmp = DXL2_STATUS_MIN + a_len;
    if (rx_len_tmp + 2 > sizeof(rx_tmp) || pkt_tmp.finish() == 0 ||
        !xfer_reply(pkt_tmp, rx_tmp, rx_len_tmp, sizeof(rx_tmp)) ||
        !mrd_dxl2_status_ck(rx_tmp, rx_len_tmp, a_id)) {
      return false;
    }
    memcpy(a_data, &rx_tmp[9], a_len);
    return true;
  }

  /// @brief レジスタに書き込み, 応答を確認する(1回の送受信).
  /// @return 正しい応答(エラーなし)を受信できればtrue.
  bool write(uint8_t a_id, uint16_t a_addr, const uint8_t *a_data, uint8_t a_len) {
    Dxl2Packet pkt_tmp;
    pkt_tmp.start(a_id, DXL2_INST_WRITE);
    pkt_tmp.put16(a_addr);
    for (int i = 0; i < a_len; i++) {
      pkt_tmp.put8(a_data[i]);
    }
    uint8_t rx_tmp[DXL2_STATUS_MIN];
    return pkt_tmp.finish() > 0 && m_uart.xfer(pkt_tmp.m_buf, pkt_tmp.m_len, rx_tmp, sizeof(rx_tmp)) &&
           mrd_dxl2_status_ck(rx_tmp, sizeof(rx_tmp), a_id);
  }

  /// @brief 起動時に確認した各スロットのモデル番号(0:応答なし). 機種で単位が違う項目(電流)の判定に使う.
  uint16_t m_model[MRD_SERVO_SLOTS] = {0};
  uint16_t m_delay_us_max = 0; // 応答遅延時間の最大(us). 0にできなかったサーボがあれば, SyncReadの待ちをその分のばす

private:
  /// @brief 1台分の確認と初期設定(応答, 応答遅延時間, 動作モード, ハードウェアエラー)を行い, 結果を1行で表示する.
  /// @param a_ix スロット番号.
  /// @param a_id ID.
  /// @return 応答があればtrue.
  bool begin_servo(int a_ix, uint8_t a_id) {
    uint16_t model_tmp = 0;
    if (!mrd_servo_boot_try([&] { return ping(a_id, model_tmp); })) {
      Serial.println("no response");
      return false;
    }
    Serial.print("model ");
    Serial.print(model_tmp);
    m_model[a_ix] = model_tmp;
    begin_return_delay(a_id);
    print_operating_mode(a_id);
    // ハードウェアエラー(過負荷, 電圧, 過熱など)を表示する. トルクが切れ, 解除にはサーボの電源の入れ直しが必要
    if (m_alert) {
      print_hw_err(a_id);
    }
    Serial.println();
    return true;
  }

  /// @brief 応答遅延時間を表示し, 0でなければ0にする(SyncReadで1台あたり最大500usの待ちを防ぐ).
  ///        0にできなかった遅延の最大を m_delay_us_max に記録する.
  void begin_return_delay(uint8_t a_id) {
    uint8_t delay_tmp = 0;
    const bool delay_read_tmp = mrd_servo_boot_try([&] { return read(a_id, DXL2_REG_RETURN_DELAY, &delay_tmp, 1); });
    Serial.print(" return delay ");
    uint16_t delay_us_tmp = 500; // 読めなければ初期値(500us)とみなす
    if (!delay_read_tmp) {
      Serial.print("read failed");
    } else {
      delay_us_tmp = delay_tmp * 2;
      Serial.print(delay_us_tmp);
      Serial.print("us");
      if (delay_tmp != 0 && SERVO_DXL_FIX_RETURN_DELAY) {
        const bool fixed_tmp = fix_return_delay(a_id);
        Serial.print(fixed_tmp ? " -> 0us" : " -> fix failed");
        delay_us_tmp = fixed_tmp ? 0 : delay_us_tmp;
      }
    }
    m_delay_us_max = max(m_delay_us_max, delay_us_tmp);
  }

  /// @brief 位置制御系のモードでなければ目標位置で動かないため知らせる.
  void print_operating_mode(uint8_t a_id) {
    uint8_t mode_tmp = 0;
    if (read(a_id, DXL2_REG_OPERATING_MODE, &mode_tmp, 1) && mode_tmp != 3 && mode_tmp != 5) {
      Serial.print(" (operating mode ");
      Serial.print(mode_tmp);
      // 4(拡張位置制御)は動くが, 目標は1回転(0〜4095)の範囲に限られる
      Serial.print(mode_tmp == 4 ? ": goals are limited to one turn)" : " is not position control)");
    }
  }

  /// @brief ハードウェアエラーの内容を読んで表示する.
  void print_hw_err(uint8_t a_id) {
    uint8_t hw_tmp = 0;
    if (read(a_id, DXL2_REG_HW_ERROR, &hw_tmp, 1)) {
      Serial.print(" [HW ERROR 0x");
      Serial.print(hw_tmp, HEX);
      Serial.print(":");
      Serial.print((hw_tmp & 0x01) ? " voltage" : "");
      Serial.print((hw_tmp & 0x04) ? " overheat" : "");
      Serial.print((hw_tmp & 0x08) ? " encoder" : "");
      Serial.print((hw_tmp & 0x10) ? " shock" : "");
      Serial.print((hw_tmp & 0x20) ? " overload" : "");
      Serial.print("]");
    } else {
      Serial.print(" [HW ERROR]");
    }
  }

  /// @brief 応答遅延時間(EEPROM)を0にする. EEPROMはトルクOFFでないと書けないので, 先にトルクOFFにする.
  ///        起動直後はもともとトルクOFFで, トルクはあとで駆動処理が指示に合わせて送り直す.
  bool fix_return_delay(uint8_t a_id) {
    const uint8_t off_tmp = 0;
    const uint8_t delay_tmp = 0;
    bool ok_tmp = write(a_id, DXL2_REG_TORQUE_ENABLE, &off_tmp, 1);
    ok_tmp = ok_tmp && write(a_id, DXL2_REG_RETURN_DELAY, &delay_tmp, 1);
    uint8_t ck_tmp = 0xFF;
    return ok_tmp && read(a_id, DXL2_REG_RETURN_DELAY, &ck_tmp, 1) && ck_tmp == 0;
  }

  bool m_alert = false; // 直前のPINGの応答でハードウェアエラーのアラートが立っていたか
};

//==================================================================================================
//  DYNAMIXELサーボの駆動処理
//==================================================================================================

/// @brief 系統のDYNAMIXELサーボクラス.
inline Dynamixel2HalfDuplexClass &mrd_dxl2_line(UartLine a_line) { return (a_line == L) ? dxl2_l : dxl2_r; }

/// @brief 系統の参照を作る.
/// @param a_line 系統(L or R).
/// @param a_meridim Meridimデータの参照.
/// @param a_sv サーボパラメータ.
MrdServoLineRef mrd_dxl2_line_ref(UartLine a_line, Meridim90Union &a_meridim, ServoParam &a_sv) {
  return mrd_servo_line_ref(a_line, DXL2, mrd_dxl2_line(a_line).uart(), mrd_dxl2_line(a_line).m_state, a_meridim, a_sv);
}

//------------------------------------------------------------------------------------
//  パラメータ系コマンド (番号と値の形式は tasks/servo_param_plan.md)
//------------------------------------------------------------------------------------

#define DXL2_MODEL_XL430_W250 1060 // 電流の制御テーブルがない(126番地は負荷)
#define DXL2_MODEL_XL330_M288 1200 // 電流の単位が1mA
#define DXL2_MODEL_XL330_M077 1190

/// @brief パラメータ系コマンドの対応表. EEPROM領域(64番地未満)はトルクOFFでないと書けない(サーボがエラーを返す).
/// @param a_cmd コマンド.
/// @param a_model モデル番号(0:不明).
/// @return レジスタの定義(m_len=0:未対応).
MrdParamReg mrd_dxl2_prm_reg(uint8_t a_cmd, uint16_t a_model) {
  const bool xl330_tmp = (a_model == DXL2_MODEL_XL330_M288 || a_model == DXL2_MODEL_XL330_M077);
  const bool no_current_tmp = (a_model == DXL2_MODEL_XL430_W250);
  const float cur_k_tmp = xl330_tmp ? 1.0f : 2.69f; // 電流の単位(mA)
  const float vel_k_tmp = DXL2_VEL_RPM * 6.0f;      // 0.229rpm → deg/s
  switch (a_cmd) {
  case 4:
  case 5:
    return mrd_prm_reg(DXL2_REG_GOAL_POS, 4, a_cmd == 4, PRM_POS, 1.0f, PRM_SIGNED);
  case 6:
    return mrd_prm_reg(DXL2_REG_PRESENT_POS, 4, false, PRM_POS, 1.0f, PRM_SIGNED);
  case 7:
    return mrd_prm_reg(144, 2, false, PRM_SCALE, 10.0f); // 0.1V → V x100
  case 8:
  case 9:
    return mrd_prm_reg(20, 4, a_cmd == 9, PRM_SCALE, 36000.0f / DXL2_POS_RES, PRM_SIGNED); // ホーミングオフセット
  case 12:
  case 13:
    return mrd_prm_reg(52, 4, a_cmd == 13, PRM_POS_NATIVE, 1.0f, PRM_SIGNED); // 最小位置(CW側)
  case 14:
  case 15:
    return mrd_prm_reg(48, 4, a_cmd == 15, PRM_POS_NATIVE, 1.0f, PRM_SIGNED); // 最大位置(CCW側)
  case 16:
  case 17:
    return mrd_prm_reg(84, 2, a_cmd == 17);
  case 18:
  case 19:
    return mrd_prm_reg(82, 2, a_cmd == 19);
  case 20:
  case 21:
    return mrd_prm_reg(80, 2, a_cmd == 21);
  case 22:
  case 23:
    return mrd_prm_reg(31, 1, a_cmd == 23);
  case 24:
  case 25:
    return no_current_tmp ? MrdParamReg() : mrd_prm_reg(38, 2, a_cmd == 25, PRM_SCALE, cur_k_tmp);
  case 26:
    return mrd_prm_reg(DXL2_REG_PRESENT_VELOCITY, 4, false, PRM_SCALE, vel_k_tmp, PRM_SIGNED); // 現在速度
  case 27:
    return mrd_prm_reg(DXL2_REG_PROFILE_VEL, 4, true, PRM_SCALE, vel_k_tmp); // 速度プロファイル(速度ベース時)
  case 28:
  case 29:
    return mrd_prm_reg(DXL2_REG_PROFILE_ACC, 4, a_cmd == 29); // 加速度プロファイル(時間ベース時はms)
  case 30:
  case 31:
    return mrd_prm_reg(36, 2, a_cmd == 31, PRM_SCALE, 0.113f); // PWM制限(0.113%)
  case 32:
  case 33:
    return mrd_prm_reg(DXL2_REG_PROFILE_VEL, 4, a_cmd == 33); // 速度プロファイル(時間ベース時は到達時間ms)
  case 36:
    return mrd_prm_reg(146, 1, false);
  case 37:
    return no_current_tmp ? MrdParamReg() : mrd_prm_reg(126, 2, false, PRM_SCALE, cur_k_tmp, PRM_SIGNED);
  case 38:
    return mrd_prm_reg(DXL2_REG_TORQUE_ENABLE, 1, false, PRM_BOOL);
  case 70:
  case 71:
    return mrd_prm_reg(DXL2_REG_RETURN_DELAY, 1, a_cmd == 71);
  default:
    return MrdParamReg();
  }
}

/// @brief DYNAMIXELのパラメータ系コマンド1件分の処理(1回の送受信).
///        3:PING, 35:ROM保存(EEPROMは書いた時点で保存されるため成功を返す), それ以外は対応表のREAD/WRITE.
///        書き込みの結果は受け取ったVAL(サーボがエラーを返した場合はエラー値).
class Dxl2ParamOp : public MrdParamOpBase {
public:
  void begin(const MrdServoLineRef &a_ln, int a_ix, uint8_t a_cmd, int16_t a_val) {
    tgt(a_ln, a_ix, a_val);
    m_scale = DXL2_POS_SCALE;
    if (a_cmd == 3) {
      m_step = PING;
      return;
    }
    if (a_cmd == 35) {
      finish(1);
      return;
    }
    if (!adopt_reg(mrd_dxl2_prm_reg(a_cmd, mrd_dxl2_line(a_ln.m_line).m_model[a_ix]))) {
      return;
    }
    m_step = m_reg.m_write ? WRITE : READ;
  }

  /// @brief 車輪の処理. サーボは速度制御モードにしておく. トルクON(必要なときだけ), 目標速度(104), 現在速度(128) の順.
  ///        速度は0.01rpm単位で, 回転方向補正を適用する. 結果は現在速度.
  void begin_wheel(const MrdServoLineRef &a_ln, int a_ix, int16_t a_speed) {
    tgt(a_ln, a_ix, a_speed);
    m_step = wheel_needs_torque() ? W_TORQUE : W_GOAL;
  }

  bool next(MrdHduartXfer &a_x) {
    size_t rx_len_tmp = DXL2_STATUS_MIN;
    switch (m_step) {
    case PING:
      m_pkt.start(id(), DXL2_INST_PING);
      rx_len_tmp += 3;
      break;
    case READ:
      m_pkt.start(id(), DXL2_INST_READ);
      m_pkt.put16(m_reg.m_addr);
      m_pkt.put16(m_reg.m_len);
      rx_len_tmp += m_reg.m_len;
      break;
    case WRITE: {
      m_pkt.start(id(), DXL2_INST_WRITE);
      m_pkt.put16(m_reg.m_addr);
      uint8_t data_tmp[4];
      mrd_prm_le_put(data_tmp, mrd_prm_encode(to_raw(), m_reg.m_sign), m_reg.m_len);
      for (int i = 0; i < m_reg.m_len; i++) {
        m_pkt.put8(data_tmp[i]);
      }
      break;
    }
    case W_TORQUE:
      m_pkt.start(id(), DXL2_INST_WRITE);
      m_pkt.put16(DXL2_REG_TORQUE_ENABLE);
      m_pkt.put8(1);
      break;
    case W_GOAL:
      m_pkt.start(id(), DXL2_INST_WRITE);
      m_pkt.put16(DXL2_REG_GOAL_VELOCITY);
      m_pkt.put32(uint32_t(int32_t(lroundf(mrd_wheel_rpm(m_val) * m_ln->m_cw[m_ix] / DXL2_VEL_RPM))));
      break;
    case W_READ:
      m_pkt.start(id(), DXL2_INST_READ);
      m_pkt.put16(DXL2_REG_PRESENT_VELOCITY);
      m_pkt.put16(4);
      rx_len_tmp += 4;
      break;
    default:
      return false;
    }
    if (m_pkt.finish() == 0) {
      finish(MRD_PRM_NA);
      return false;
    }
    mrd_servo_xfer(a_x, m_ln->m_uart, m_pkt.m_buf, m_pkt.m_len, m_rx, rx_len_tmp);
    return true;
  }

  void complete(const MrdHduartXfer &a_x) {
    uint8_t err_tmp = 0;
    const size_t got_tmp = mrd_dxl2_rx_unstuff(*a_x.m_uart, m_rx, a_x.m_rx_got, sizeof(m_rx));
    const bool ok_tmp = got_tmp == a_x.m_rx_len && mrd_dxl2_status_ck_err(m_rx, a_x.m_rx_len, id(), err_tmp);
    if (!ok_tmp || err_tmp != 0) {
      fail(ok_tmp, m_step >= W_TORQUE);
      return;
    }
    switch (m_step) {
    case PING:
      finish(1);
      break;
    case READ:
      finish(to_val(mrd_prm_decode(mrd_prm_le_get(&m_rx[9], m_reg.m_len), m_reg.m_len, m_reg.m_sign)));
      break;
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
      finish(mrd_wheel_val(mrd_dxl2_i32_get(&m_rx[9]) * DXL2_VEL_RPM * m_ln->m_cw[m_ix]));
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

  Dxl2Packet m_pkt;
  uint8_t m_rx[DXL2_STATUS_MIN + 4 + 2]; // +2: バイトスタッフィング
};

/// @brief DYNAMIXELサーボ1系統分の1フレームの処理を, 1回ずつの送受信に分けて進める.
///        コマンド1のサーボは目標位置へ動かし, それ以外は脱力する. いずれも現在位置を読み取ってm_tgtに格納する.
///        [1] 目標位置, [2] トルク, [3] SyncReadで現在位置, [4] 前フレームで読めなかったサーボを1台だけ個別READ, の順.
class Dxl2LineStepper : public MrdParamLineStepper<Dxl2ParamOp> {
public:
  /// @param a_ln 系統の参照.
  /// @param a_all_mount パラメータ系コマンドのスロットを除かないマウント状態(パラメータ系コマンドの実行用).
  /// @param a_num 処理するサーボ数.
  Dxl2LineStepper(const MrdServoLineRef &a_ln, const int *a_all_mount, int a_num)
      : MrdParamLineStepper<Dxl2ParamOp>(a_ln, a_all_mount, a_num) {}

  void skip_reads() override { m_skip_reads = true; }

protected:
  bool next_main(MrdHduartXfer &a_x) override {
    while (m_phase != DONE) {
      size_t len_tmp = 0;
      size_t rx_len_tmp = 0;
      unsigned long timeout_tmp = 0; // 0: 系統の設定値(SERVO_TIMEOUT_L/R)
      const Phase cur_tmp = m_phase;
      switch (m_phase) {
      case GOAL:
        len_tmp = build_goal();
        m_phase = TORQUE;
        break;
      case TORQUE:
        len_tmp = build_torque();
        m_phase = SYNC_READ;
        break;
      case SYNC_READ:
        if (m_skip_reads) { // このフレームは現在位置を読まない(全サーボ前回の値. 目標位置を送った後に行う)
          mrd_servo_past_keep_all(m_ln, m_num);
          m_phase = DONE;
          break;
        }
        len_tmp = build_sync_read();
        // mrd_hduart_xfer_poll() は全応答の転送時間(m_rx_len)に, タイムアウトを余裕として足して待つ.
        // 応答遅延時間を0にできなかったサーボは応答が遅れるので, その分を余裕に足す
        rx_len_tmp = m_sync_num * DXL2_POS_REPLY;
        timeout_tmp = (m_sync_num * mrd_dxl2_line(m_ln.m_line).m_delay_us_max + 999) / 1000;
        if (timeout_tmp > 0) {
          timeout_tmp += m_ln.m_uart->timeout_ms();
        }
        m_phase = RETRY;
        break;
      case RETRY:
        len_tmp = build_retry();
        rx_len_tmp = DXL2_POS_REPLY;
        m_phase = DONE;
        break;
      default:
        break;
      }
      if (len_tmp > 0) {
        m_sent_phase = cur_tmp;
        mrd_servo_xfer(a_x, m_ln.m_uart, m_pkt.m_buf, len_tmp, m_rx, rx_len_tmp, timeout_tmp);
        return true;
      }
    }
    return false;
  }

  void complete_main(const MrdHduartXfer &a_x) override {
    const size_t got_tmp = mrd_dxl2_rx_unstuff(*a_x.m_uart, m_rx, a_x.m_rx_got, sizeof(m_rx));
    if (m_sent_phase == SYNC_READ) {
      complete_sync_read(got_tmp);
    } else if (m_sent_phase == RETRY) {
      const bool ok_tmp = got_tmp == DXL2_POS_REPLY && mrd_dxl2_status_ck(m_rx, DXL2_POS_REPLY, m_ln.m_id[m_retry_ix]);
      complete_one(m_retry_ix, ok_tmp, m_rx);
    }
  }

private:
  enum Phase : uint8_t { GOAL,
                         TORQUE,
                         SYNC_READ,
                         RETRY,
                         DONE };

  /// @brief 目標位置のSyncWriteを作る(トルクONで, このフレームに送るサーボのみ).
  ///        送るサーボはトルクのパケットが m_torque を書き換える前に選ぶ.
  size_t build_goal() {
    bool send_tmp[MRD_SERVO_SLOTS];
    mrd_servo_pick_sends(m_ln, send_tmp, m_num, SERVO_DXL2_SEND_PER_FRAME,
                         [this](int a_ix) { return mrd_dxl2_id_valid(m_ln.m_id[a_ix]); });
    m_pkt.start(DXL2_ID_BROADCAST, DXL2_INST_SYNC_WRITE);
    m_pkt.put16(DXL2_REG_GOAL_POS);
    m_pkt.put16(4);
    int cnt_tmp = 0;
    for (int i = 0; i < m_num; i++) {
      if (!send_tmp[i]) {
        continue;
      }
      m_pkt.put8(m_ln.m_id[i]);
      m_pkt.put32(mrd_dxl2_deg2pos(m_ln.m_tgt[i], m_ln.m_trim[i], m_ln.m_cw[i]));
      cnt_tmp++;
    }
    return cnt_tmp > 0 ? m_pkt.finish() : 0;
  }

  /// @brief トルクのSyncWriteを作る. ON/OFFが変わったサーボと, 定期的な送り直しのフレームでは全サーボ.
  ///        ONは目標位置を送った後に行い, 古い目標位置へ動くのを防ぐ.
  size_t build_torque() {
    m_pkt.start(DXL2_ID_BROADCAST, DXL2_INST_SYNC_WRITE);
    m_pkt.put16(DXL2_REG_TORQUE_ENABLE);
    m_pkt.put16(1);
    const int cnt_tmp = mrd_servo_torque_each(m_ln, m_num, [this](int a_ix, int8_t a_want) {
      if (!mrd_dxl2_id_valid(m_ln.m_id[a_ix])) {
        return false; // 範囲外のIDは送らない
      }
      m_pkt.put8(m_ln.m_id[a_ix]);
      m_pkt.put8(a_want);
      return true;
    });
    return cnt_tmp > 0 ? m_pkt.finish() : 0;
  }

  /// @brief 前フレームで読めたサーボ(m_err==0)のうち, 前回の続きから最大 SERVO_DXL2_READ_PER_FRAME 台のSyncReadを作る.
  ///        読めなかったサーボはこのフレームの値を前回の値にしておく([4]で読めたものは上書きされる).
  ///        選ばなかったサーボも前回の値にする(エラー状態は変えない).
  size_t build_sync_read() {
    m_pkt.start(DXL2_ID_BROADCAST, DXL2_INST_SYNC_READ);
    m_pkt.put16(DXL2_REG_PRESENT_POS);
    m_pkt.put16(4);
    m_sync_num = 0;
    for (int i = 0; i < m_num; i++) {
      m_excluded[i] = false;
      if (!m_ln.m_mount[i]) {
        continue;
      }
      if (!mrd_dxl2_id_valid(m_ln.m_id[i])) { // 範囲外のIDは送らず失敗にする
        mrd_servo_read_apply(m_ln, i, false, 0.0f);
        continue;
      }
      m_excluded[i] = (m_ln.m_err[i] != 0);
    }
    bool sel_tmp[MRD_SERVO_SLOTS];
    mrd_servo_pick_reads(m_ln, sel_tmp, m_ln.m_st->m_read_cursor, m_num, max(SERVO_DXL2_READ_PER_FRAME, 1),
                         [this](int a_ix) { return mrd_dxl2_id_valid(m_ln.m_id[a_ix]) && !m_excluded[a_ix]; });
    for (int i = 0; i < m_num; i++) { // 応答は並べた順に届くので, スロットの順に並べる
      if (sel_tmp[i]) {
        m_pkt.put8(m_ln.m_id[i]);
        m_sync_ix[m_sync_num++] = i;
      }
    }
    return m_sync_num > 0 ? m_pkt.finish() : 0;
  }

  /// @brief SyncReadの応答を解析する. 応答はID順に続くが, 応答しないサーボがあっても取り違えないよう,
  ///        ヘッダとCRCが正しいパケットをIDで照合する.
  ///        見つからなかったサーボは, 最後に受信できたサーボより前なら失敗とする.
  ///        後ろのサーボは先頭の1台だけを失敗とし, 残りは前回の値のまま次のフレームで読み直す.
  ///        先頭の1台が応答しないせいで後続も応答できなかったかもしれないため(その1台は次のフレームでSyncReadから外れる).
  /// @param a_got 受信できたバイト数.
  void complete_sync_read(size_t a_got) {
    bool done_tmp[MRD_SERVO_SLOTS] = {false};
    size_t pos_tmp = 0;
    while (pos_tmp + DXL2_POS_REPLY <= a_got) {
      const uint8_t *p_tmp = &m_rx[pos_tmp];
      const int k_tmp = find_sync(p_tmp[4]);
      if (k_tmp < 0 || done_tmp[k_tmp] || !mrd_dxl2_status_ck(p_tmp, DXL2_POS_REPLY, p_tmp[4])) {
        pos_tmp++; // 同期が外れている場合は1バイトずつずらしてヘッダを探す
        continue;
      }
      complete_one(m_sync_ix[k_tmp], true, p_tmp);
      done_tmp[k_tmp] = true;
      pos_tmp += DXL2_POS_REPLY;
    }
    int last_done_tmp = -1;
    for (int k = 0; k < m_sync_num; k++) {
      if (done_tmp[k]) {
        last_done_tmp = k;
      }
    }
    bool blamed_tmp = false; // 最後に受信できたサーボより後ろで, 失敗とした1台
    for (int k = 0; k < m_sync_num; k++) {
      if (done_tmp[k]) {
        continue;
      }
      if (k < last_done_tmp || !blamed_tmp) {
        complete_one(m_sync_ix[k], false, nullptr);
        blamed_tmp = blamed_tmp || (k > last_done_tmp);
      } else {
        mrd_servo_past_keep(m_ln, m_sync_ix[k]);
      }
    }
  }

  /// @brief SyncReadの対象からIDを探す.
  /// @return 対象内の番号. 見つからなければ-1.
  int find_sync(uint8_t a_id) const {
    for (int k = 0; k < m_sync_num; k++) {
      if (m_ln.m_id[m_sync_ix[k]] == a_id) {
        return k;
      }
    }
    return -1;
  }

  /// @brief SyncReadから外したサーボを1台だけ個別のREADで確認する(順番に1フレーム1台).
  ///        このフレームのSyncReadで失敗したサーボは対象にしない(同じフレームで二重に数えないため).
  ///        つながっていないサーボ(m_stat != 0)は, 読む番のフレームだけ対象にする(MrdServoLineRef::read_due).
  size_t build_retry() {
    for (int n = 0; n < m_num; n++) {
      const int ix_tmp = (m_ln.m_st->m_retry_cursor + n) % m_num;
      if (m_excluded[ix_tmp] && m_ln.read_due(ix_tmp)) {
        m_ln.m_st->m_retry_cursor = (ix_tmp + 1) % m_num;
        m_retry_ix = ix_tmp;
        m_pkt.start(m_ln.m_id[ix_tmp], DXL2_INST_READ);
        m_pkt.put16(DXL2_REG_PRESENT_POS);
        m_pkt.put16(4);
        return m_pkt.finish();
      }
    }
    return 0;
  }

  /// @brief 1台分の現在位置の応答を反映する.
  void complete_one(int a_ix, bool a_ok, const uint8_t *a_reply) {
    mrd_servo_read_apply(m_ln, a_ix, a_ok,
                         a_ok ? mrd_dxl2_pos2deg(mrd_dxl2_i32_get(&a_reply[9]), m_ln.m_trim[a_ix], m_ln.m_cw[a_ix]) : 0.0f);
  }

  Phase m_phase = GOAL;
  bool m_skip_reads = false;                      // このフレームは現在位置を読まないか(混在時の交互読み出し, マスターコマンド2)
  Phase m_sent_phase = GOAL;                      // 直前に送った処理
  int m_sync_ix[MRD_SERVO_SLOTS];                 // SyncReadの対象のサーボのインデックス(ID順に応答が並ぶ)
  int m_sync_num = 0;                             // SyncReadの対象数
  bool m_excluded[MRD_SERVO_SLOTS] = {false};     // 前フレームで読めずSyncReadから外したサーボ
  int m_retry_ix = -1;                            // 個別READの対象のサーボのインデックス
  Dxl2Packet m_pkt;                               // 送信パケット
  uint8_t m_rx[MRD_SERVO_SLOTS * (DXL2_POS_REPLY + 1)]; // 応答(SyncReadは全サーボ分が続けて届く. +1: バイトスタッフィング)
};

#endif // __MERIDIAN_SERVO_DYNAMIXEL2_H__
