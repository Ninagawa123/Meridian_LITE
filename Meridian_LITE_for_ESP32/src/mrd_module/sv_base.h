#ifndef __MERIDIAN_SERVO_BASE_H__
#define __MERIDIAN_SERVO_BASE_H__

// サーボ通信の土台. どのプロトコルでも使う部分を置く.
//   1. 半二重UART             : TX/RX/DIRの3本でサーボ線1本を送受信する
//   2. 2系統の並行送受信      : L/R系統を同時に動かす(ステッパー)
//   3. サーボの共通処理       : フレーム番号, スロットの扱い, パラメータ系コマンドの状態
//   4. 各プロトコル層の共通部品: 角度の変換, 起動時の処理, 系統の状態, パラメータ系コマンドの実行
// mrd_servo.h と各プロトコル層(sv_*.h)から読み込む. ここでは sv_*.h を読み込まないので,
// 読み込みが循環しない(mrd_servo.h から sv_*.h, sv_*.h から sv_base.h の向きだけ).

// ヘッダファイルの読み込み
#include "config.h"
#include "main.h"

// ライブラリ導入
#include <driver/gpio.h>
#include <driver/uart.h> // uart_flush_input(受信FIFOの読み捨て)
#include <hal/gpio_ll.h>
#include <hal/uart_ll.h>
#include <new>          // placement new(系統ごとのステッパーの生成)
#include <xtensa/hal.h> // xthal_get_ccount(区切り受信の時間計測)

//==================================================================================================
//  1. 半二重UART(プロトコルによらない共通部分)
//==================================================================================================
//
// ESP32のTX/RX/DIRの3本で, 半二重のサーボ線を動かす共通部分.
// 各プロトコル層は, 駆動中は mrd_hduart_xfer_start/poll, 起動時の確認と設定は xfer() でこのクラスを使う.
// ボーレートとフレーム形式(ICSは8E1, ほかは8N1等)はプロトコル層が begin() で指定する.
//
// 想定回路(SN74LXC1T45, VCCA=3.3V / VCCB=サーボ信号電圧):
//   ESP32 TX  ---+-- A    B -- サーボ信号線
//   ESP32 RX  ---+
//   ESP32 DIR ------- DIR  (H: A->B 送信, L: B->A 受信)
//   この回路では送信したバイトがRXにエコーされる(ECHO_ON).
//   TXとA端子が直結なので, 受信中(A端子が出力)はTXピンの出力を切ってぶつかりを防ぐ(a_tx_release).
//   3ステートバッファの回路(送信中はRX無効)ではエコーされない(ECHO_OFF).
//   ECHO_AUTO なら begin() でダミーバイトを送ってエコーの有無を調べる.

/// @brief TXピンの出力をON/OFFする. UARTとピンの対応付け(GPIOマトリクス)は変えない.
///        gpio_ll_output_disable() は対応付けも外してしまうので使わない.
///        先に GPIO.func_out_sel_cfg[a_pin].oen_sel = 1 で, 出力有効の制御をGPIOレジスタ側にしておく.
/// @param a_pin TXピン番号. 負の場合は何もしない.
/// @param a_on trueで出力ON, falseで出力OFF(ハイインピーダンス).
__attribute__((always_inline)) static inline void mrd_hduart_tx_output(int8_t a_pin, bool a_on) {
  if (a_pin < 0) {
    return;
  }
  if (a_pin < 32) {
    if (a_on) {
      GPIO.enable_w1ts = (1u << a_pin);
    } else {
      GPIO.enable_w1tc = (1u << a_pin);
    }
  } else {
    if (a_on) {
      GPIO.enable1_w1ts.val = (1u << (a_pin - 32));
    } else {
      GPIO.enable1_w1tc.val = (1u << (a_pin - 32));
    }
  }
}

#define MRD_HDUART_CRITICAL_BYTES 8   // 送信完了待ちで割り込みを止める送信FIFOの残りバイト数
#define MRD_HDUART_STUCK_MS       150 // 割り込みを止めて送信完了を待つ上限(ms). UARTが止まっても, 割り込みの監視(300ms)で再起動しないようにする
#define MRD_HDUART_RX_BUF         512 // 受信バッファ(byte). DYNAMIXELのSyncRead(15台で応答225byte)を2系統分受けられる大きさ
#define MRD_HDUART_TX_MAX         128 // 1パケットの最大長(送信エコーの照合バッファ). 各プロトコルのパケットはこれ以下にする

// 既知の制限. 割り込みを止める時間と, もう片方の系統の受信FIFO.
//   mrd_hduart_send_and_dir_rx_multi() は応答のあるパケットの送信中ずっと, mrd_hduart_framed_reply_multi() は
//   区切り受信の間ずっと, 割り込みを止める(UARTの割り込みが動くこのコアで).
//   その間, UARTドライバはもう片方の系統の受信バイトを, 128byteの受信FIFOから取り出せない.
//   届くバイト数 = 割り込み停止時間 × (もう片方のボーレート / 10). まだ読んでいない分と合わせて128に届くと
//   FIFOがあふれ, もう片方の応答が欠ける(RECV_REPLY_PARTIAL やフレーム落ち).
//   あふれうるのは, もう片方でエコー + 応答が128byte以上になる送受信だけ. このファームでは
//   DYNAMIXEL 2.0 の SyncRead がそれにあたる(要求のエコー約30byte + 1台15byte. 約7台以上).
//   危ない組み合わせ(もう片方が DXL2 SyncRead で, 約 1280 / t_off[ms] kbps 以上. FIFOに未読があればもっと低い).
//   t_off はこの系統のパケットの割り込み停止時間:
//     - Hitec HSR の区切り受信, 2byte, 19200bps(t_off 約1.15ms). もう片方が約1.1Mbps以上
//     - ICS, 3byte 8E1, 115200bps(約0.29ms). もう片方が約4.5Mbps以上
//     - 8byteのREAD(FEETECH / DXL1 / FUTABA), 115200bps(約0.69ms). もう片方が約1.9Mbps以上
//     - DXL2 のREAD, 14byte, 57600bps(約2.4ms). もう片方が約0.5Mbps以上
//   両系統が同じ速度か, 速い方の系統のエコー + 応答がすべて128byte未満なら問題ない.

/// @brief UARTの送信完了を待ってDIRピンをLOW(受信)にする.
///        サーボは送信完了の直後に応答を始めるので, DIRの切替が数us遅れるだけで応答の先頭が欠ける.
///        フラッシュキャッシュのミスや割り込みで遅れないよう, IRAM上で割り込みを止めて
///        送信完了をレジスタで待ち, DIRもレジスタで直接切り替える.
///        割り込みを止めるのは送信FIFOの残りが MRD_HDUART_CRITICAL_BYTES 以下になってから.
///        長いパケット(応答のないFEETECHのSyncWrite等)でも, 止める時間は8バイト分(1Mbpsで約80us)以内.
///        8バイト以下のパケット(ICSの各命令, FEETECHのREAD)は送信直後から割り込みを止める.
///        クラス内のインライン関数にはIRAM_ATTRを付けられないので, 非インラインの関数にしている.
/// @param a_hw 対象UARTのレジスタ.
/// @param a_pin_dir DIRピン番号.
/// @param a_pin_tx_release 受信中に出力を切るTXピン番号(切らない場合は-1).
/// @param a_mux 割り込み停止用のスピンロック.
static void __attribute__((noinline)) IRAM_ATTR mrd_hduart_wait_tx_and_dir_rx(uart_dev_t *a_hw, int8_t a_pin_dir,
                                                                              int8_t a_pin_tx_release,
                                                                              portMUX_TYPE *a_mux) {
  while (UART_LL_FIFO_DEF_LEN - uart_ll_get_txfifo_len(a_hw) > MRD_HDUART_CRITICAL_BYTES) {
  }
  const uint32_t limit_tmp = ets_get_cpu_frequency() * 1000UL * MRD_HDUART_STUCK_MS; // CPUサイクル
  portENTER_CRITICAL(a_mux);
  const uint32_t t0_tmp = xthal_get_ccount();
  while (!uart_ll_is_tx_idle(a_hw) && xthal_get_ccount() - t0_tmp < limit_tmp) {
  }
  mrd_hduart_tx_output(a_pin_tx_release, false);      // 先にTXを切ってからA端子を出力にする
  gpio_ll_set_level(&GPIO, (gpio_num_t)a_pin_dir, 0); // LOW:受信
  portEXIT_CRITICAL(a_mux);
}

/// @brief 複数系統の送信開始から受信切替までを, 割り込みを止めた状態でまとめて行う.
///        各系統を送信方向にして送信FIFOへ直接書き込み, 送信が終わった系統からすぐDIRをLOW(受信)にする.
///        送信開始と受信切替の間にほかの処理を挟まないので, ほかの系統の送信開始や割り込みで
///        受信切替が遅れて応答の先頭が欠けることがない(応答遅延0のFEETECHサーボでも間に合う).
///        割り込みを止める時間は一番長い系統の送信時間(FEETECHのREAD 8バイト, 1Mbpsで約80us).
///        送信中はずっと割り込みを止めるので, この系統が遅く, もう片方が速いと, もう片方の受信FIFO(128byte)が
///        あふれることがある(MRD_HDUART_TX_MAX の下の「既知の制限」を参照).
/// @param a_hw 対象UARTのレジスタ(a_num個).
/// @param a_pin_dir DIRピン番号(a_num個).
/// @param a_pin_tx_release 受信中に出力を切るTXピン番号(a_num個, 切らない場合は-1).
/// @param a_tx 送信データ(a_num個. DRAM上に置く).
/// @param a_len 送信データ数(a_num個. 送信FIFO長以下).
/// @param a_num 系統数(1または2).
/// @param a_mux 割り込み停止用のスピンロック.
static void __attribute__((noinline)) IRAM_ATTR mrd_hduart_send_and_dir_rx_multi(
    uart_dev_t *const *a_hw, const int8_t *a_pin_dir, const int8_t *a_pin_tx_release, const uint8_t *const *a_tx,
    const size_t *a_len, int a_num, portMUX_TYPE *a_mux) {
  portENTER_CRITICAL(a_mux);
  for (int i = 0; i < a_num; i++) {
    gpio_ll_set_level(&GPIO, (gpio_num_t)a_pin_dir[i], 1); // 先にA端子を入力(送信方向)にしてから
    mrd_hduart_tx_output(a_pin_tx_release[i], true);       // TXを出力する
    uart_ll_write_txfifo(a_hw[i], a_tx[i], a_len[i]);
  }
  uint32_t pending_tmp = (1u << a_num) - 1;
  uint32_t started_tmp = 0;                                                          // 送信中を一度確認した系統(書き込み直後は状態の反映が遅れ, 誤判定するため)
  const uint32_t limit_tmp = ets_get_cpu_frequency() * 1000UL * MRD_HDUART_STUCK_MS; // CPUサイクル
  const uint32_t t0_tmp = xthal_get_ccount();
  while (pending_tmp != 0) {
    if (xthal_get_ccount() - t0_tmp >= limit_tmp) { // UARTが止まったら受信方向に戻して終える(応答なしになる)
      for (int i = 0; i < a_num; i++) {
        mrd_hduart_tx_output(a_pin_tx_release[i], false);
        gpio_ll_set_level(&GPIO, (gpio_num_t)a_pin_dir[i], 0);
      }
      break;
    }
    for (int i = 0; i < a_num; i++) {
      const uint32_t bit_tmp = 1u << i;
      if (!(pending_tmp & bit_tmp)) {
        continue;
      }
      if (!uart_ll_is_tx_idle(a_hw[i])) {
        started_tmp |= bit_tmp;
      } else if (started_tmp & bit_tmp) {
        mrd_hduart_tx_output(a_pin_tx_release[i], false);      // 先にTXを切ってからA端子を出力にする
        gpio_ll_set_level(&GPIO, (gpio_num_t)a_pin_dir[i], 0); // LOW:受信
        pending_tmp &= ~bit_tmp;
      }
    }
  }
  portEXIT_CRITICAL(a_mux);
}

/// @brief 返信をホストの区切りで受ける(Hitec HSRの読み出し命令). 送信完了後, 送信方向のまま呼ぶ.
///        Hitecのサーボは返信のスタート/ストップビットを出さず, ホストが送る0x00のデータビットの間だけ
///        線をLOWに引いて返信を書く. そこで各系統の送信FIFOへ0x00を a_bytes 個書き込み,
///        TXピンでスタートビットを見つけたらすぐ線を開放し, 最後のデータビットを読んだ後に送信方向へ戻す.
///        ストップビットはUART自身が出すので, 区切りはUARTの実際の出力と合う. 返信はエコーの後にRXに入る.
///        信号反転(アイドルLOW, スタートビットHIGH)の線だけ対応. 2系統の区切りは別々に扱う.
///        割り込みを止める時間は a_bytes 分の送信時間(19200bps 8N2の2バイトで約1.15ms).
///        この間に速いもう片方の系統の受信FIFOがあふれることがある(MRD_HDUART_TX_MAX の下の「既知の制限」を参照).
/// @param a_hw 対象UARTのレジスタ(a_num個).
/// @param a_pin_dir DIRピン番号(a_num個).
/// @param a_pin_tx TXピン番号(a_num個. 入力も有効にしておく).
/// @param a_pin_tx_release 開放中に出力を切るTXピン番号(a_num個. 切らない場合は-1).
/// @param a_num 系統数(1または2).
/// @param a_bytes 返信のバイト数(8以下).
/// @param a_release_cyc スタートビットを見つけてから送信方向へ戻すまでのCPUサイクル数(a_num個).
/// @param a_timeout_cyc 各ビットの待ちのタイムアウト(CPUサイクル数).
/// @param a_mux 割り込み停止用のスピンロック.
static void __attribute__((noinline)) IRAM_ATTR mrd_hduart_framed_reply_multi(
    uart_dev_t *const *a_hw, const int8_t *a_pin_dir, const int8_t *a_pin_tx, const int8_t *a_pin_tx_release,
    int a_num, size_t a_bytes, const uint32_t *a_release_cyc, uint32_t a_timeout_cyc, portMUX_TYPE *a_mux) {
  enum : uint8_t { WAIT_START,
                   RELEASED,
                   WAIT_STOP,
                   DONE };
  const uint8_t zeros_tmp[8] = {0};
  uint8_t state_tmp[2] = {DONE, DONE};
  size_t left_tmp[2] = {0, 0};
  uint32_t t0_tmp[2] = {0, 0};
  portENTER_CRITICAL(a_mux);
  for (int i = 0; i < a_num; i++) {
    uart_ll_write_txfifo(a_hw[i], zeros_tmp, a_bytes);
    state_tmp[i] = WAIT_START;
    left_tmp[i] = a_bytes;
    t0_tmp[i] = xthal_get_ccount();
  }
  bool busy_tmp = true;
  while (busy_tmp) {
    busy_tmp = false;
    for (int i = 0; i < a_num; i++) {
      const uint32_t now_tmp = xthal_get_ccount();
      switch (state_tmp[i]) {
      case WAIT_START: // スタートビット(反転時HIGH)を待ち, 線を開放してサーボに書き込ませる
        if (gpio_ll_get_level(&GPIO, (gpio_num_t)a_pin_tx[i])) {
          mrd_hduart_tx_output(a_pin_tx_release[i], false);
          gpio_ll_set_level(&GPIO, (gpio_num_t)a_pin_dir[i], 0);
          state_tmp[i] = RELEASED;
          t0_tmp[i] = now_tmp;
        } else if (now_tmp - t0_tmp[i] > a_timeout_cyc) {
          state_tmp[i] = DONE;
        }
        break;
      case RELEASED: // 最後のデータビットの読み取り後に送信方向へ戻す(TXはデータ0=HIGHを出している)
        if (now_tmp - t0_tmp[i] >= a_release_cyc[i]) {
          gpio_ll_set_level(&GPIO, (gpio_num_t)a_pin_dir[i], 1);
          mrd_hduart_tx_output(a_pin_tx_release[i], true);
          state_tmp[i] = WAIT_STOP;
          t0_tmp[i] = now_tmp;
        }
        break;
      case WAIT_STOP: // ストップビット(LOW)に入るのを待つ(次のスタートビットの検出のため)
        if (!gpio_ll_get_level(&GPIO, (gpio_num_t)a_pin_tx[i]) || now_tmp - t0_tmp[i] > a_timeout_cyc) {
          state_tmp[i] = (--left_tmp[i] > 0) ? WAIT_START : DONE;
          t0_tmp[i] = now_tmp;
        }
        break;
      default:
        break;
      }
      busy_tmp = busy_tmp || state_tmp[i] != DONE;
    }
  }
  portEXIT_CRITICAL(a_mux);
}

class MrdHalfDuplexUart {
public:
  enum EchoMode : uint8_t {
    ECHO_OFF = 0, // エコーなし(3ステートバッファの回路)
    ECHO_ON = 1,  // エコーあり(SN74LXC1T45の回路)
    ECHO_AUTO = 2 // begin() で自動判定
  };

  /// @brief コンストラクタ.
  /// @param a_serial 使用するHardwareSerial.
  /// @param a_pin_rx RXピン番号.
  /// @param a_pin_tx TXピン番号.
  /// @param a_pin_dir 送受信切替ピン番号(H:送信, L:受信).
  /// @param a_echo_mode 送信エコーの扱い(ECHO_OFF, ECHO_ON, ECHO_AUTO).
  /// @param a_timeout_ms 受信タイムアウト(ms).
  /// @param a_tx_release 受信中にTXピンの出力を切るか. TXとRXが同じ信号線に直結の回路ではtrue.
  MrdHalfDuplexUart(HardwareSerial *a_serial, int8_t a_pin_rx, int8_t a_pin_tx, int8_t a_pin_dir,
                    uint8_t a_echo_mode, unsigned long a_timeout_ms, bool a_tx_release = false)
      : m_serial(a_serial), m_pin_rx(a_pin_rx), m_pin_tx(a_pin_tx), m_pin_dir(a_pin_dir),
        m_echo_mode(a_echo_mode), m_echo(a_echo_mode == ECHO_ON), m_timeout_ms(a_timeout_ms),
        m_pin_tx_release(a_tx_release ? a_pin_tx : -1) {}

  /// @brief 通信を開始する. プロトコルを切り替えるときの再設定にも使える.
  /// @param a_baud 通信速度(bps).
  /// @param a_cfg フレーム形式(SERIAL_8E1, SERIAL_8N1など).
  /// @param a_invert 信号を反転するか(Hitec HSR: アイドルLOW).
  /// @param a_idle_tx 送受信の合間を送信方向で待つか. 待機中もESP32側が線を駆動するプロトコル(Hitec, XBUS)で使う.
  ///        falseなら受信方向で待つ(ICS, FEETECH等).
  /// @return 開始できればtrue.
  bool begin(unsigned long a_baud, uint32_t a_cfg, bool a_invert = false, bool a_idle_tx = false) {
    if (m_serial == nullptr) {
      return false;
    }
    m_idle_tx = a_idle_tx;
    m_baud = a_baud;
    pinMode(m_pin_dir, OUTPUT);
    dir_rx();
    if (!m_began) {
      m_serial->setRxBufferSize(MRD_HDUART_RX_BUF); // begin() より前でないと変えられない
    }
    m_serial->begin(a_baud, a_cfg, m_pin_rx, m_pin_tx, a_invert);
    m_uart_hw = UART_LL_GET_HW(m_serial == &Serial1 ? 1 : (m_serial == &Serial2 ? 2 : 0));
    if (m_pin_tx_release >= 0) {
      // TXとA端子がどちらも出力しない瞬間に信号線が浮かないよう, プルアップする
      gpio_pullup_en((gpio_num_t)m_pin_rx);
      // TXの出力有効をUARTではなくGPIOレジスタで制御する(begin() のたびに設定し直す)
      GPIO.func_out_sel_cfg[m_pin_tx_release].oen_sel = 1;
      mrd_hduart_tx_output(m_pin_tx_release, false); // 受信状態から開始
    }
    if (a_invert) {
      gpio_ll_input_enable(&GPIO, (gpio_num_t)m_pin_tx); // 区切り受信でスタートビットを検出するため
    }
    m_serial->setTimeout(m_timeout_ms);
    if (m_echo_mode == ECHO_AUTO) {
      m_echo = detect_echo();
    }
    m_began = true;
    idle();
    return true;
  }

  /// @brief 送受信の合間の待機状態にする. begin() で a_idle_tx を指定したなら送信方向にし, それ以外は何もしない.
  ///        送受信が終わるたびに呼ぶ(xfer() と mrd_hduart_xfer_poll() の中では呼んである).
  void idle() {
    if (m_idle_tx) {
      dir_tx();
    }
  }

  /// @brief 送信エコー・受信タイムアウト・TXの切り離しを設定し直す(起動時に EEPROM の設定を入れるため).
  ///        begin() の前に呼ぶ. 引数の意味はコンストラクタと同じ.
  void configure(uint8_t a_echo_mode, unsigned long a_timeout_ms, bool a_tx_release) {
    m_echo_mode = a_echo_mode;
    m_echo = (a_echo_mode == ECHO_ON);
    m_timeout_ms = a_timeout_ms;
    m_pin_tx_release = a_tx_release ? m_pin_tx : -1;
  }

  /// @brief 送信エコーを処理しているか(ECHO_AUTO なら判定の結果).
  bool has_echo() const { return m_echo; }

  /// @brief 既定の受信タイムアウト(ms).
  unsigned long timeout_ms() const { return m_timeout_ms; }

  /// @brief 1回の送受信を行う(begin_send, end_send, recv_wait の順).
  /// @param a_tx 送信データ.
  /// @param a_tx_len 送信データ数.
  /// @param a_rx 受信データ格納先.
  /// @param a_rx_len 受信データ数(0なら送信のみ).
  /// @return 送信エコーが一致し, 指定数の応答を受信できればtrue.
  bool xfer(const uint8_t *a_tx, size_t a_tx_len, uint8_t *a_rx, size_t a_rx_len) {
    if (!begin_send(a_tx, a_tx_len)) {
      return false;
    }
    end_send();
    const bool ok_tmp = recv_wait(a_rx, a_rx_len);
    idle();
    return ok_tmp;
  }

  //------------------------------------------------------------------------------------
  //  分割API. 送信と, 受信切替・受信を分けて進めるときに使う(mrd_hduart_xfer_start/poll)
  //  例) begin_send, tx_done() を待つ, end_send, recv_now の順
  //------------------------------------------------------------------------------------

  /// @brief 送信を開始する. 送信完了は待たない.
  /// @param a_tx 送信データ.
  /// @param a_tx_len 送信データ数.
  /// @return 開始できればtrue.
  bool begin_send(const uint8_t *a_tx, size_t a_tx_len) {
    if (!m_began) {
      return false;
    }

    // 前回の残りデータを破棄
    flush_rx();

    // エコー照合用に送信データを控える(バッファを超える分は照合せずに読み捨てる)
    m_tx_len = a_tx_len;
    memcpy(m_tx_copy, a_tx, min(a_tx_len, sizeof(m_tx_copy)));

    dir_tx();
    m_serial->write(a_tx, a_tx_len);
    return true;
  }

  /// @brief 送信完了を待ち, 受信に切り替える(詳しくは mrd_hduart_wait_tx_and_dir_rx).
  ///        RXバッファは消さない. エコーと応答はこの後 recv_wait() で読む.
  void end_send() { mrd_hduart_wait_tx_and_dir_rx(m_uart_hw, m_pin_dir, m_pin_tx_release, &m_dir_mux); }

  //------------------------------------------------------------------------------------
  //  複数系統の同時送信API. 応答のある命令を, 複数系統で重ねて送るときに使う
  //  例) prepare_send, send_multi(&uart_tmp, 1), recv_now の順(mrd_hduart_xfer_start/poll. 2系統を重ねることもできる)
  //------------------------------------------------------------------------------------

  /// @brief 送信の準備(前回の残りデータの破棄と, エコー照合用の控え)だけを行う. 送信は send_multi() で行う.
  /// @param a_tx 送信データ.
  /// @param a_tx_len 送信データ数(送信FIFO長以下).
  /// @return 準備できればtrue.
  bool prepare_send(const uint8_t *a_tx, size_t a_tx_len) {
    if (!m_began || a_tx_len == 0 || a_tx_len > sizeof(m_tx_copy) || a_tx_len > UART_LL_FIFO_DEF_LEN) {
      return false;
    }
    flush_rx();
    m_tx_len = a_tx_len;
    memcpy(m_tx_copy, a_tx, a_tx_len);
    return true;
  }

  /// @brief prepare_send() 済みの系統の, 送信開始から受信切替までを割り込みを止めてまとめて行う
  ///        (詳しくは mrd_hduart_send_and_dir_rx_multi). RXバッファは消さない. この後 recv_wait() で読む.
  /// @param a_uart 対象の系統(a_num個).
  /// @param a_num 系統数(1または2).
  static void send_multi(MrdHalfDuplexUart *const *a_uart, int a_num) {
    uart_dev_t *hw_tmp[2];
    int8_t dir_tmp[2];
    int8_t rel_tmp[2];
    const uint8_t *tx_tmp[2];
    size_t len_tmp[2];
    const int num_tmp = min(a_num, 2);
    for (int i = 0; i < num_tmp; i++) {
      hw_tmp[i] = a_uart[i]->m_uart_hw;
      dir_tmp[i] = a_uart[i]->m_pin_dir;
      rel_tmp[i] = a_uart[i]->m_pin_tx_release;
      tx_tmp[i] = a_uart[i]->m_tx_copy;
      len_tmp[i] = a_uart[i]->m_tx_len;
    }
    mrd_hduart_send_and_dir_rx_multi(hw_tmp, dir_tmp, rel_tmp, tx_tmp, len_tmp, num_tmp, &a_uart[0]->m_dir_mux);
  }

  /// @brief begin_send() 済みの系統の送信完了を待ち, 返信 a_bytes バイトをホストの区切りで受ける
  ///        (詳しくは mrd_hduart_framed_reply_multi). 終わったときは送信方向. 返信はこの後 recv_wait() で読む.
  /// @param a_uart 対象の系統(a_num個).
  /// @param a_num 系統数(1または2).
  /// @param a_bytes 返信のバイト数(8以下).
  static void framed_reply_multi(MrdHalfDuplexUart *const *a_uart, int a_num, size_t a_bytes) {
    uart_dev_t *hw_tmp[2];
    int8_t dir_tmp[2];
    int8_t tx_tmp[2];
    int8_t rel_tmp[2];
    uint32_t release_tmp[2];
    const int num_tmp = min(a_num, 2);
    const uint32_t cyc_per_us_tmp = getCpuFrequencyMhz();
    unsigned long baud_min_tmp = 0;
    for (int i = 0; i < num_tmp; i++) {
      MrdHalfDuplexUart *uart_tmp = a_uart[i];
      // 先に送ったパケットの送信完了を待つ(区切りの前の待ちは急がない).
      // 書き込み直後は送信状態の反映が遅れるので, 送信FIFOが空かどうかも見る.
      // UARTが止まっても抜けるよう, 待つのは MRD_HDUART_STUCK_MS まで
      const uint32_t limit_tmp = ets_get_cpu_frequency() * 1000UL * MRD_HDUART_STUCK_MS; // CPUサイクル
      const uint32_t t0_tmp = xthal_get_ccount();
      while ((uart_ll_get_txfifo_len(uart_tmp->m_uart_hw) < UART_LL_FIFO_DEF_LEN || !uart_ll_is_tx_idle(uart_tmp->m_uart_hw)) &&
             xthal_get_ccount() - t0_tmp < limit_tmp) {
      }
      hw_tmp[i] = uart_tmp->m_uart_hw;
      dir_tmp[i] = uart_tmp->m_pin_dir;
      tx_tmp[i] = uart_tmp->m_pin_tx;
      rel_tmp[i] = uart_tmp->m_pin_tx_release;
      // スタート + データ8ビットのうち, 最後のデータビットの中央(8.5ビット目)を少し過ぎた8.75ビット目まで開放する
      const unsigned long baud_tmp = max(uart_tmp->m_baud, 1200UL);
      release_tmp[i] = uint32_t(lroundf(8.75f * 1000000.0f / baud_tmp * cyc_per_us_tmp));
      baud_min_tmp = (baud_min_tmp == 0) ? baud_tmp : min(baud_min_tmp, baud_tmp);
    }
    if (num_tmp <= 0) {
      return;
    }
    const uint32_t timeout_tmp = uint32_t(lroundf(24.0f * 1000000.0f / baud_min_tmp * cyc_per_us_tmp)); // 2バイト分
    mrd_hduart_framed_reply_multi(hw_tmp, dir_tmp, tx_tmp, rel_tmp, num_tmp, min(a_bytes, size_t(8)), release_tmp,
                                  timeout_tmp, &a_uart[0]->m_dir_mux);
  }

  /// @brief 送信エコーを照合して読み捨て, 応答を受信する.
  /// @param a_rx 受信データ格納先.
  /// @param a_rx_len 受信データ数(0なら照合のみ).
  /// @param a_timeout_ms 応答の受信タイムアウト(ms). 0ならコンストラクタで指定した値.
  ///        複数のサーボが続けて応答する命令(DYNAMIXELのSyncRead等)で長く待つときに指定する.
  /// @return 送信エコーが一致し, 指定数の応答を受信できればtrue.
  bool recv_wait(uint8_t *a_rx, size_t a_rx_len, unsigned long a_timeout_ms = 0) {
    m_last_recv_len = 0;
    // エコーは応答より先にRXバッファに入っているので, 先頭から照合して読み捨てる.
    // 1バイトずつ読むと毎回ロックを取るので, まとめて読む
    if (m_echo) {
      size_t done_tmp = 0;
      while (done_tmp < m_tx_len) {
        uint8_t echo_tmp[32];
        const size_t n_tmp = min(sizeof(echo_tmp), m_tx_len - done_tmp);
        if (m_serial->readBytes(echo_tmp, n_tmp) != n_tmp) {
          m_last_recv_result = RECV_ECHO_SHORT;
          return false;
        }
        for (size_t k = 0; k < n_tmp; k++) {
          const size_t idx_tmp = done_tmp + k;
          if (idx_tmp < sizeof(m_tx_copy) && echo_tmp[k] != m_tx_copy[idx_tmp]) {
            m_last_recv_result = RECV_ECHO_MISMATCH;
            return false;
          }
        }
        done_tmp += n_tmp;
      }
    }

    if (a_rx_len == 0) {
      m_last_recv_result = RECV_OK;
      return true;
    }
    if (a_timeout_ms > 0) {
      m_serial->setTimeout(a_timeout_ms);
    }
    const size_t got_tmp = m_serial->readBytes(a_rx, a_rx_len);
    if (a_timeout_ms > 0) {
      m_serial->setTimeout(m_timeout_ms);
    }
    m_last_recv_len = got_tmp;
    m_last_recv_result = (got_tmp == a_rx_len) ? RECV_OK : (got_tmp == 0 ? RECV_REPLY_NONE : RECV_REPLY_PARTIAL);
    return got_tmp == a_rx_len;
  }

  /// @brief 応答の続きを受信する. エコーの照合はせず, 待つのは受信タイムアウトまで.
  ///        応答が思った長さより長かったとき(DYNAMIXEL 2.0 のバイトスタッフィング)に使う.
  /// @return 受信できたバイト数.
  size_t recv_more(uint8_t *a_rx, size_t a_len) { return m_serial->readBytes(a_rx, a_len); }

  /// @brief 直前の recv_wait() で受信できた応答のバイト数(途中までの応答を解析するときに使う).
  size_t last_recv_len() const { return m_last_recv_len; }

  //------------------------------------------------------------------------------------
  //  待たない送受信のための操作. 系統ごとに別々に進めるときに使う(mrd_hduart_xfer_start/poll)
  //------------------------------------------------------------------------------------

  /// @brief begin_send() で送り始めたデータの送信が終わったか(送信FIFOが空で, 送信中でない).
  bool tx_done() const { return uart_ll_get_txfifo_len(m_uart_hw) >= UART_LL_FIFO_DEF_LEN && uart_ll_is_tx_idle(m_uart_hw); }

  /// @brief 受信バッファにあるバイト数(エコーを含む).
  size_t rx_available() const { return size_t(max(m_serial->available(), 0)); }

  /// @brief 受信バッファにあるデータだけで recv_wait() を行う(待たない).
  ///        エコーが揃っていなければ RECV_ECHO_SHORT. 応答が足りなければ途中まで読んで失敗にする.
  /// @param a_rx 受信データ格納先.
  /// @param a_rx_len 受信データ数(0なら照合のみ).
  /// @return 送信エコーが一致し, 指定数の応答を受信できればtrue.
  bool recv_now(uint8_t *a_rx, size_t a_rx_len) {
    m_last_recv_len = 0;
    if (m_echo) {
      if (rx_available() < m_tx_len) {
        flush_rx();
        m_last_recv_result = RECV_ECHO_SHORT;
        return false;
      }
      size_t done_tmp = 0;
      while (done_tmp < m_tx_len) {
        uint8_t echo_tmp[32];
        const size_t n_tmp = m_serial->read(echo_tmp, min(sizeof(echo_tmp), m_tx_len - done_tmp));
        for (size_t k = 0; k < n_tmp; k++) {
          const size_t idx_tmp = done_tmp + k;
          if (idx_tmp < sizeof(m_tx_copy) && echo_tmp[k] != m_tx_copy[idx_tmp]) {
            m_last_recv_result = RECV_ECHO_MISMATCH;
            return false;
          }
        }
        done_tmp += n_tmp;
      }
    }
    if (a_rx_len == 0) {
      m_last_recv_result = RECV_OK;
      return true;
    }
    const size_t got_tmp = m_serial->read(a_rx, min(a_rx_len, rx_available()));
    m_last_recv_len = got_tmp;
    m_last_recv_result = (got_tmp == a_rx_len) ? RECV_OK : (got_tmp == 0 ? RECV_REPLY_NONE : RECV_REPLY_PARTIAL);
    return got_tmp == a_rx_len;
  }

  /// @brief 通信速度(bps).
  unsigned long baud() const { return m_baud; }

  /// @brief 直前の送信データ数(エコーのバイト数).
  size_t tx_len() const { return m_tx_len; }

  /// @brief 通信速度だけを切り替える(begin()より軽い).
  ///        フレーム形式と信号の反転は変えないので, 8N1のプロトコル同士でだけ使う. 送受信の合間に呼ぶ.
  void set_baud(unsigned long a_baud) {
    if (a_baud == m_baud || !m_began) {
      return;
    }
    m_serial->updateBaudRate(a_baud);
    m_baud = a_baud;
  }

  /// @brief recv_wait() の結果の種類.
  enum RecvResult : uint8_t {
    RECV_OK = 0,            // 成功
    RECV_ECHO_SHORT = 1,    // 送信エコーが足りない
    RECV_ECHO_MISMATCH = 2, // 送信エコーが一致しない(信号線上のぶつかり等)
    RECV_REPLY_NONE = 3,    // 応答が1バイトも来ない
    RECV_REPLY_PARTIAL = 4, // 応答が途中までしか来ない(先頭欠け等)
    RECV_RESULT_NUM = 5
  };

  /// @brief 直前の recv_wait() の結果の種類(RecvResult).
  uint8_t last_recv_result() const { return m_last_recv_result; }

private:
  /// @brief 受信バッファに残っているデータを読み捨てる. ドライバのバッファに加え, まだ割り込みで移していない
  ///        UARTの受信FIFOの分も消す(uart_flush_input). HardwareSerial::flush(false) と違い, 送信完了を待たない.
  void flush_rx() {
    uart_flush_input(m_serial == &Serial1 ? UART_NUM_1 : (m_serial == &Serial2 ? UART_NUM_2 : UART_NUM_0));
    while (m_serial->available() > 0) { // peek() で取り置いた1バイトはドライバのバッファにないので, ここで読む
      m_serial->read();
    }
  }

  /// @brief ダミーバイトを送り, RXにエコーされるかを調べる.
  ///        0x55はICSではコマンドバイト(MSB=1)でなく, DXL/FEETECH/FUTABAではヘッダがないので, どのサーボも無視する.
  ///        エコーのない回路では1バイトも返らないので, 1回でも受信できればエコーありとする.
  ///        通信速度の切替直後の雑音等で1回取りこぼしても, 誤判定しない.
  /// @return いずれかの試行でエコーを受信できればtrue.
  bool detect_echo() {
    const uint8_t probe_tmp = 0x55;
    const int trials_tmp = 5;
    bool echo_tmp = false;
    for (int i = 0; i < trials_tmp && !echo_tmp; i++) {
      delay(1); // 切替直後の雑音を読み捨ててから試す
      flush_rx();
      dir_tx();
      m_serial->write(probe_tmp);
      m_serial->flush();
      dir_rx();
      uint8_t rcv_tmp;
      echo_tmp = (m_serial->readBytes(&rcv_tmp, 1) == 1 && rcv_tmp == probe_tmp);
    }
    flush_rx();
    return echo_tmp;
  }

  // 送信は先にA端子を入力にしてからTXを出力する. 受信は先にTXを切ってからA端子を出力にする
  inline void dir_tx() {
    digitalWrite(m_pin_dir, HIGH);
    mrd_hduart_tx_output(m_pin_tx_release, true);
  }
  inline void dir_rx() {
    mrd_hduart_tx_output(m_pin_tx_release, false);
    digitalWrite(m_pin_dir, LOW);
  }

  HardwareSerial *m_serial;
  int8_t m_pin_rx;
  int8_t m_pin_tx;
  int8_t m_pin_dir;
  uint8_t m_echo_mode;
  bool m_echo;
  unsigned long m_timeout_ms;
  bool m_began = false;
  bool m_idle_tx = false;                                // 送受信の合間を送信方向で待つか
  unsigned long m_baud = 0;                              // 通信速度(bps). 区切り受信の時間計算に使う
  uart_dev_t *m_uart_hw = nullptr;                       // 送信完了をレジスタで確認するためのUART
  portMUX_TYPE m_dir_mux = portMUX_INITIALIZER_UNLOCKED; // 送信完了待ち・受信切替の割り込み停止用
  int8_t m_pin_tx_release;                               // 受信中に出力を切るTXピン(-1:切らない)
  uint8_t m_tx_copy[MRD_HDUART_TX_MAX];                  // エコー照合用の送信データの控え
  size_t m_tx_len = 0;                                   // 直前の送信データ数
  uint8_t m_last_recv_result = RECV_OK;                  // 直前の recv_wait() の結果の種類
  size_t m_last_recv_len = 0;                            // 直前の recv_wait() で受信できた応答のバイト数
};

//==================================================================================================
//  2. 2系統の並行送受信(プロトコルによらない共通部分)
//==================================================================================================
//
// L/R系統の送受信を並行して行う. 系統ごとにプロトコルが違ってもよい(例えば L=FEETECH, R=ICS. 逆でもよい).
// 各プロトコル層は MrdLineStepper を実装し, 「次に送るパケット」と「結果の反映」を1回ずつ用意する.
// 各系統は自分のペースで進む(mrd_servo_lines_run). 片方が長い応答を待つ間も, もう片方は次の送受信を進める.

/// @brief 1系統分の1回の送受信.
struct MrdHduartXfer {
  MrdHalfDuplexUart *m_uart = nullptr; // nullptrか m_tx_len=0 なら送らない(m_ok=falseになる)
  const uint8_t *m_tx = nullptr;       // 送信データ
  size_t m_tx_len = 0;                 // 送信データ数
  uint8_t *m_rx = nullptr;             // 受信データ格納先
  size_t m_rx_len = 0;                 // 受信データ数(0なら送信のみ)
  unsigned long m_timeout_ms = 0;      // 受信タイムアウト(ms, 0:系統の既定値)
  unsigned long m_hold_us = 0;         // 送信完了後, 次の送信まで線を開放して待つ時間(us). 返信を読まずに返信枠だけ空けるとき(Hitecの位置命令)に使う
  bool m_framed = false;               // 返信をホストの区切りで受けるか(Hitecの読み出し命令. m_rx_lenバイト)
  bool m_ok = false;                  // 結果(エコー照合と受信に成功すればtrue)
  size_t m_rx_got = 0;                // 受信できたバイト数(途中までの応答の解析用)

  // 待たない送受信(mrd_hduart_xfer_start/poll)の進み具合
  enum Phase : uint8_t {
    XF_TX,   // 送信の完了待ち(応答なしと区切り受信)
    XF_RX,   // エコーと応答の受信待ち
    XF_HOLD, // 返信枠の待ち(m_hold_us)
    XF_DONE  // 完了
  };
  Phase m_phase = XF_DONE;
  uint32_t m_t0_us = 0;   // 受信待ちを始めた時刻(us)
  uint32_t m_done_us = 0; // 受信が終わった時刻(us)
};

/// @brief 1回の送受信を始める(待たない). 続けて mrd_hduart_xfer_poll() で完了まで進める.
///        応答ありなら, 応答の先頭を欠かさないよう, 送信開始から受信切替まで割り込みを止めて行う(send_multi).
///        応答なしと区切り受信なら, ドライバ経由で送り始め, 送信完了は mrd_hduart_xfer_poll() で見る.
/// @param a_x 送受信. 結果(m_ok, m_rx_got)は完了時に入る.
/// @return 送り始められればtrue. falseなら送っていない(m_ok=false).
bool mrd_hduart_xfer_start(MrdHduartXfer &a_x) {
  a_x.m_ok = false;
  a_x.m_rx_got = 0;
  a_x.m_phase = MrdHduartXfer::XF_DONE;
  if (a_x.m_uart == nullptr || a_x.m_tx_len == 0) {
    return false;
  }
  MrdHalfDuplexUart *uart_tmp = a_x.m_uart;
  if (a_x.m_rx_len > 0 && !a_x.m_framed) {
    if (!uart_tmp->prepare_send(a_x.m_tx, a_x.m_tx_len)) {
      return false;
    }
    MrdHalfDuplexUart::send_multi(&uart_tmp, 1);
    a_x.m_t0_us = micros();
    a_x.m_phase = MrdHduartXfer::XF_RX;
  } else {
    if (!uart_tmp->begin_send(a_x.m_tx, a_x.m_tx_len)) {
      return false;
    }
    a_x.m_phase = MrdHduartXfer::XF_TX;
  }
  return true;
}

/// @brief mrd_hduart_xfer_start() で始めた送受信を進める(待たない). 呼ぶたびにできるところまで進める.
///        送信完了, 受信切替(または区切り受信), エコーと応答の受信, 返信枠の待ち, 待機状態(idle) の順に進む.
///        受信はエコーと応答が揃うか, タイムアウト(転送時間 + 受信タイムアウト)で終える.
/// @param a_x 送受信.
/// @return 完了したらtrue(結果は a_x.m_ok, a_x.m_rx_got).
bool mrd_hduart_xfer_poll(MrdHduartXfer &a_x) {
  MrdHalfDuplexUart *uart_tmp = a_x.m_uart;
  if (a_x.m_phase == MrdHduartXfer::XF_TX) {
    if (!uart_tmp->tx_done()) {
      return false;
    }
    if (a_x.m_framed && a_x.m_rx_len > 0) {
      MrdHalfDuplexUart::framed_reply_multi(&uart_tmp, 1, a_x.m_rx_len);
    } else {
      uart_tmp->end_send();
    }
    a_x.m_t0_us = micros();
    a_x.m_phase = MrdHduartXfer::XF_RX;
  }
  if (a_x.m_phase == MrdHduartXfer::XF_RX) {
    const size_t need_tmp = (uart_tmp->has_echo() ? uart_tmp->tx_len() : 0) + a_x.m_rx_len;
    // 転送時間(1バイト11ビットで見積もる)と受信タイムアウトを足した時間まで待つ
    const uint32_t limit_us_tmp = uint32_t(uint64_t(need_tmp) * 11000000ULL / max(uart_tmp->baud(), 1200UL)) +
                                  (a_x.m_timeout_ms > 0 ? a_x.m_timeout_ms : uart_tmp->timeout_ms()) * 1000UL;
    if (uart_tmp->rx_available() < need_tmp && micros() - a_x.m_t0_us < limit_us_tmp) {
      return false;
    }
    a_x.m_ok = uart_tmp->recv_now(a_x.m_rx, a_x.m_rx_len);
    a_x.m_rx_got = uart_tmp->last_recv_len();
    a_x.m_done_us = micros();
    a_x.m_phase = MrdHduartXfer::XF_HOLD;
  }
  if (a_x.m_phase == MrdHduartXfer::XF_HOLD) {
    // 返信枠を空けるため, 受信が終わってから指定時間, 受信方向のまま待つ
    if (a_x.m_hold_us > 0 && micros() - a_x.m_done_us < a_x.m_hold_us) {
      return false;
    }
    uart_tmp->idle();
    a_x.m_phase = MrdHduartXfer::XF_DONE;
  }
  return a_x.m_phase == MrdHduartXfer::XF_DONE;
}

/// @brief 1系統分のサーボ処理を, 1回ずつの送受信に分けて進めるためのインタフェース.
class MrdLineStepper {
public:
  virtual ~MrdLineStepper() {}
  /// @brief 次の送受信を準備する.
  /// @return 準備できればtrue. この系統の処理が終わっていればfalse.
  virtual bool next(MrdHduartXfer &a_x) = 0;
  /// @brief next() で準備した送受信の結果を反映する.
  virtual void complete(const MrdHduartXfer &a_x) = 0;
  /// @brief このフレームは現在位置を読まない(FEETECHのSTS/SCSの交互読み出し等).
  ///        next() より前に呼ぶ. 読まないサーボは前回の値になる. 対応しないプロトコル(ICS, PMX, Hitec, XBUS)は何もしない.
  virtual void skip_reads() {}
};

/// @brief 複数系統の処理を, 系統ごとに別々に最後まで実行する.
///        各系統は送受信が終わったら結果を反映し, 次の送受信を始める. 片方が長い応答を待つ間も
///        もう片方は先に進むので, 全体の時間はほぼ長い方の系統で決まる. L/Rの並びやプロトコルの組み合わせによらない.
///        応答の先頭を欠かさないための割り込み停止(送信から受信切替まで)は系統ごとに行う.
///        その間にもう片方へ届いたデータはUARTの受信FIFO(128byte)に残る. ただし128byte以上届くと
///        FIFOがあふれ, その応答が欠ける(危ない速度の組み合わせは MRD_HDUART_TX_MAX の下の「既知の制限」を参照).
/// @param a_st 各系統の処理(nullptrなら処理しない). 添字は系統([0]:L, [1]:R).
/// @param a_num 系統数(2以下).
void mrd_servo_lines_run(MrdLineStepper *const *a_st, int a_num) {
  const int num_tmp = min(a_num, 2);
  MrdHduartXfer x_tmp[2];
  bool active_tmp[2] = {false, false};
  bool busy_tmp[2] = {false, false};
  for (int l = 0; l < num_tmp; l++) {
    active_tmp[l] = (a_st[l] != nullptr);
  }
  while (active_tmp[0] || active_tmp[1]) {
    for (int l = 0; l < num_tmp; l++) {
      if (!active_tmp[l]) {
        continue;
      }
      if (!busy_tmp[l]) {
        x_tmp[l] = MrdHduartXfer();
        if (!a_st[l]->next(x_tmp[l])) {
          active_tmp[l] = false;
          continue;
        }
        if (!mrd_hduart_xfer_start(x_tmp[l])) { // 送れなかったとき(UARTなし, 送信データなし等)は失敗として反映
          a_st[l]->complete(x_tmp[l]);
          continue;
        }
        busy_tmp[l] = true;
      }
      if (!mrd_hduart_xfer_poll(x_tmp[l])) {
        continue;
      }
      busy_tmp[l] = false;
      a_st[l]->complete(x_tmp[l]);
    }
  }
}

//==================================================================================================
//  3. サーボの共通処理(フレーム番号, スロットの扱い, パラメータ系コマンドの状態)
//==================================================================================================
//
// 各プロトコル層(sv_*.h)の共通部品は 4. にある. ここには, どのプロトコルにも関わる
// 「Meridimのサーボコマンドの解釈」と「系統の組み立て」を置く.

/// @brief サーボ駆動のフレーム番号. mrd_servo_drive_lite() の呼び出しごとに1増える.
///        50Hzで動かすサーボ(PWM, Hitec, XBUS)は, Meridianの100Hzのフレームを偶数/奇数で使い分ける.
static uint32_t mrd_servo_frame = 0;

//------------------------------------------------------------------------------------
//  3.1 サーボのパラメータ系コマンド(Meridim90 汎化コマンド)の状態
//------------------------------------------------------------------------------------
//
// サーボごとのコマンド(Meridimの[i*2])の下位8bitが3以上なら, そのサーボのパラメータを読み書きする.
// 上位ビットの意味:
//   bit15 スルー. 通信せず, 受信した値をそのまま返す.
//   bit14 返信時のサーボエラーフラグ.
//   bit13 車輪. 下位8bitが1のとき, VALを速度(0.01rpm)として送り, 現在速度を返す.
//         車輪モードはサーボ側で先に設定しておく(PMXは制御モードを自動で切り替える).
// 番号と値の形式は tasks/servo_param_plan.md (3〜38はgs2d準拠, 50以降は各社固有).
// このファームではパラメータ系コマンド・車輪・スルーを使わない(mrd_servo_slot_mode() が常に通常を返す).
//   コマンドの下位8bitが1なら位置指定, それ以外は脱力. 各プロトコル層の実行処理は残っているが動かない.
// コマンドかVALが変わったフレームで1回だけ実行し, 結果を持って返し続ける. その間, そのサーボの
// 通常の処理(トルク, 目標位置, 現在位置)は行わない(トルク状態と位置はそのまま). 実行は各プロトコルの
// ステッパーの最後に, そのサーボの位置指示の代わりに行う.

#define MRD_PRM_MIN       3      // パラメータ系コマンドの最小値
#define MRD_PRM_ERR_FLAG  0x4000 // 返信のサーボエラーフラグ(コマンドのbit14)
#define MRD_PRM_NA        -32768 // 返信のVAL: 未対応(機種にない項目, 対応していないコマンド)
#define MRD_PRM_NO_REPLY  -32767 // 返信のVAL: 応答なし
#define MRD_PRM_SERVO_ERR -32766 // 返信のVAL: サーボがエラーを返した(トルクON中のEEPROM書き込み等)
#define MRD_CMD_THROUGH   0x8000 // コマンドのbit15: スルー
#define MRD_CMD_WHEEL     0x2000 // コマンドのbit13: 車輪(無限回転)

/// @brief スロットの扱い(コマンドの値で決まる).
enum MrdSlotMode : uint8_t {
  MRD_SLOT_NORMAL = 0, // 通常(0/2:脱力, 1:位置)
  MRD_SLOT_PARAM,      // パラメータ系コマンド(下位8bitが3以上)
  MRD_SLOT_WHEEL,      // 車輪(bit13 かつ下位8bitが1)
  MRD_SLOT_THROUGH     // スルー(bit15)
};

/// @brief コマンドの値からスロットの扱いを決める. このファームでは常に通常(パラメータ系コマンド・車輪・スルーは使わない).
inline uint8_t mrd_servo_slot_mode(short a_cmd) {
  (void)a_cmd;
  return MRD_SLOT_NORMAL;
}

/// @brief 1スロット分のパラメータ系コマンド・車輪・スルーの状態.
struct MrdServoParamSlot {
  uint8_t m_mode = MRD_SLOT_NORMAL; // MrdSlotMode. NORMAL以外のスロットは通常の処理(トルク, 目標位置, 現在位置)から外す
  uint8_t m_cmd = 0;                // 実行中か保持中のコマンド(0:なし)
  int16_t m_val = 0;                // 受け取ったVAL(車輪は速度0.01rpm)
  int16_t m_result = 0;             // 結果(返信のVAL. 車輪は現在速度0.01rpm)
  bool m_due = false;               // 未実行(このフレームで実行する. 車輪は毎フレーム)
};

/// @brief 系統ごとのパラメータ系コマンドの状態([0]:L, [1]:R). mrd_servo_prm_prepare() で更新する.
static MrdServoParamSlot mrd_servo_prm[2][MRD_SERVO_SLOTS];

/// @brief パラメータ系コマンドの結果がエラー値か.
inline bool mrd_servo_prm_is_err(int16_t a_result) { return a_result <= MRD_PRM_SERVO_ERR; }

/// @brief 同じプロトコルとして扱うサーボタイプの代表値(FEETECHのSTS/SCSは61).
constexpr int mrd_servo_family(int a_type) { return (a_type == FTCSCS) ? FTCSTS : a_type; }

/// @brief 系統のマウント状態(1系統に1種類のサーボ. 2種類は混ぜない).
/// @param a_line 系統(L or R).
/// @param a_type サーボタイプ(使わない).
/// @param a_sv サーボパラメータ.
/// @param a_drive 使わない. パラメータ系コマンドを使わないので, 駆動用と実行用は同じ.
/// @return 系統のマウント状態の配列.
const int *mrd_servo_line_mount(UartLine a_line, int a_type, const ServoParam &a_sv, bool a_drive = true) {
  (void)a_type;
  (void)a_drive;
  return (a_line == L) ? a_sv.m_ixl_mount : a_sv.m_ixr_mount;
}

//------------------------------------------------------------------------------------
//  3.2 サーボのパラメータ系コマンドの共通処理
//------------------------------------------------------------------------------------

/// @brief パラメータ系コマンドに対応するサーボタイプか(ICS, DYNAMIXEL 1.0/2.0, FEETECH, FUTABA, PMX, Hitec).
constexpr bool mrd_servo_prm_supported(int a_type) {
  return a_type == KOICS3 || a_type == DXL1 || a_type == DXL2 || mrd_servo_family(a_type) == FTCSTS ||
         a_type == FTBRSX || a_type == KOPMX || a_type == HTCHSR;
}

/// @brief 車輪(bit13)に対応するサーボタイプか(DYNAMIXEL 1.0/2.0, FEETECH, PMX). 車輪モードはサーボ側で事前に設定する(PMXは自動で切り替える).
constexpr bool mrd_servo_wheel_supported(int a_type) {
  return a_type == DXL1 || a_type == DXL2 || mrd_servo_family(a_type) == FTCSTS || a_type == KOPMX;
}

/// @brief フレームの最初に, スロットごとのコマンドからスロットの扱いを決め, 実行待ちを決める.
///        パラメータ系コマンドは, 受け取ったコマンドとVALを前回と比べ, 変わっていれば実行待ちにする.
///        車輪は毎フレーム実行待ちにする(VALは速度). スルーと通常は状態を消す(パラメータ系コマンドを再実行できる).
///        マウントしていないスロットと, 対応しないサーボのスロットは未対応の結果にする(通信しない).
/// @param a_meridim Meridimデータ.
/// @param a_l_type L系統のサーボタイプ.
/// @param a_r_type R系統のサーボタイプ.
/// @param a_sv サーボパラメータ.
void mrd_servo_prm_prepare(const Meridim90Union &a_meridim, int a_l_type, int a_r_type, const ServoParam &a_sv) {
  for (int l = 0; l < 2; l++) {
    const int orig_tmp = (l == 0) ? MRD_L_ORIGIDX : MRD_R_ORIGIDX;
    const int line_type_tmp = (l == 0) ? a_l_type : a_r_type;
    const int *mount_tmp = (l == 0) ? a_sv.m_ixl_mount : a_sv.m_ixr_mount;
    for (int i = 0; i < MRD_SERVO_SLOTS; i++) {
      MrdServoParamSlot &slot_tmp = mrd_servo_prm[l][i];
      const short raw_tmp = a_meridim.sval[orig_tmp + i * 2];
      const uint8_t cmd_tmp = mrd_servo_cmd_low8_get(raw_tmp);
      const int16_t val_tmp = a_meridim.sval[orig_tmp + 1 + i * 2];
      const uint8_t mode_tmp = mrd_servo_slot_mode(raw_tmp);
      if (mode_tmp == MRD_SLOT_NORMAL || mode_tmp == MRD_SLOT_THROUGH) {
        slot_tmp = MrdServoParamSlot();
        slot_tmp.m_mode = mode_tmp;
        continue;
      }
      if (mode_tmp == MRD_SLOT_PARAM && slot_tmp.m_mode == MRD_SLOT_PARAM && slot_tmp.m_cmd == cmd_tmp &&
          slot_tmp.m_val == val_tmp) {
        continue; // 実行済み(結果を返し続ける)
      }
      if (slot_tmp.m_mode != mode_tmp) {
        slot_tmp = MrdServoParamSlot();
        slot_tmp.m_mode = mode_tmp;
      }
      slot_tmp.m_cmd = cmd_tmp;
      slot_tmp.m_val = val_tmp;
      slot_tmp.m_due = true;
      if (mode_tmp == MRD_SLOT_PARAM) {
        slot_tmp.m_result = 0;
      }
      const bool supported_tmp = (mode_tmp == MRD_SLOT_PARAM) ? mrd_servo_prm_supported(line_type_tmp)
                                                              : mrd_servo_wheel_supported(line_type_tmp);
      if (i >= a_sv.m_num_max || !mount_tmp[i] || line_type_tmp == NOSERVO || !supported_tmp) {
        slot_tmp.m_result = MRD_PRM_NA;
        slot_tmp.m_due = false;
      }
    }
  }
}

//==================================================================================================
//  4. サーボの各プロトコル層(sv_*.h)の共通部品
//==================================================================================================
//
// 4.1 角度と位置値の変換        : どのサーボも「中央からの角度 x 1degあたりの位置値」で位置を表す
// 4.2 起動時の共通処理          : 接続の表示, 通信速度の確認
// 4.3 系統の状態と参照          : 1系統分のサーボの設定(ID, トリム等)と状態をまとめて扱う
// 4.4 パラメータ系コマンドの値  : サーボのレジスタの値と, Meridimで送るVAL(int16)の換算
// 4.5 パラメータ系コマンドの実行: 1件ずつの手順(MrdParamOpBase)と, それを通常の処理の後に行うステッパー
//
// PC はパラメータ系コマンド(Parameter Command)の略. Meridimのサーボコマンドの下位8bitが3以上のもの.

//------------------------------------------------------------------------------------
//  4.1 角度と位置値の変換
//------------------------------------------------------------------------------------

/// @brief 角度(degree)を位置値に変換する.
/// @param a_degree 角度(degree).
/// @param a_trim トリム値(degree).
/// @param a_cw 回転方向補正値(+1 or -1).
/// @param a_k 1degあたりの位置値.
/// @param a_center 0degに対応する位置値.
/// @param a_min 位置値の最小値.
/// @param a_max 位置値の最大値.
/// @return 位置値.
inline int mrd_servo_deg2pos(float a_degree, float a_trim, int a_cw, float a_k, float a_center, float a_min,
                             float a_max) {
  float x_tmp = a_center + (a_trim * a_k) + (a_degree * a_k * a_cw);
  if (x_tmp > a_max) {
    x_tmp = a_max;
  } else if (x_tmp < a_min) {
    x_tmp = a_min;
  }
  return static_cast<int>(lroundf(x_tmp));
}

/// @brief 位置値を角度(degree)に変換する. mrd_servo_deg2pos の逆変換.
inline float mrd_servo_pos2deg(int a_pos, float a_trim, int a_cw, float a_k, float a_center) {
  return (a_pos - a_center - (a_trim * a_k)) / a_k * a_cw;
}

/// @brief サーボの位置値の尺度. プロトコルごと(機種ごと)に1つ決める.
struct MrdPosScale {
  float m_per_deg; // 1degあたりの位置値
  float m_center;  // 0degに対応する位置値
  float m_min;     // 位置値の最小値
  float m_max;     // 位置値の最大値
};

/// @brief 尺度を使って角度(degree)を位置値にする.
inline int mrd_servo_scale_deg2pos(float a_degree, float a_trim, int a_cw, const MrdPosScale &a_s) {
  return mrd_servo_deg2pos(a_degree, a_trim, a_cw, a_s.m_per_deg, a_s.m_center, a_s.m_min, a_s.m_max);
}

/// @brief 尺度を使って位置値を角度(degree)にする.
inline float mrd_servo_scale_pos2deg(int a_pos, float a_trim, int a_cw, const MrdPosScale &a_s) {
  return mrd_servo_pos2deg(a_pos, a_trim, a_cw, a_s.m_per_deg, a_s.m_center);
}

/// @brief CRC16(左送り, 初期値0, 反転なし)を計算する. 多項式はプロトコルで違う(DYNAMIXEL 2.0 は0x8005, PMX は0x1021).
inline uint16_t mrd_servo_crc16(const uint8_t *a_data, size_t a_len, uint16_t a_poly) {
  uint16_t crc_tmp = 0;
  for (size_t i = 0; i < a_len; i++) {
    crc_tmp ^= uint16_t(a_data[i]) << 8;
    for (int b = 0; b < 8; b++) {
      crc_tmp = (crc_tmp & 0x8000) ? uint16_t((crc_tmp << 1) ^ a_poly) : uint16_t(crc_tmp << 1);
    }
  }
  return crc_tmp;
}

//------------------------------------------------------------------------------------
//  4.2 起動時の共通処理
//------------------------------------------------------------------------------------

#define MRD_SERVO_BOOT_RETRY 3 // 起動時にサーボの応答を確認する試行回数

/// @brief 起動時の1台分の表示の名前 "UART_L XXX [i] ID n" を出す.
/// @param a_line_name 系統名("L"など).
/// @param a_proto プロトコル名("DXL2"など).
/// @param a_ix スロット番号.
/// @param a_id サーボのID.
inline void mrd_servo_slot_name_print(const char *a_line_name, const char *a_proto, int a_ix, int a_id) {
  Serial.print("UART_");
  Serial.print(a_line_name);
  Serial.print(" ");
  Serial.print(a_proto);
  Serial.print(" [");
  Serial.print(a_ix);
  Serial.print("] ID ");
  Serial.print(a_id);
}

/// @brief 起動時の1台分の表示の先頭 "UART_L XXX [i] ID n: " を出す(続けて結果を表示する).
inline void mrd_servo_slot_print(const char *a_line_name, const char *a_proto, int a_ix, int a_id) {
  mrd_servo_slot_name_print(a_line_name, a_proto, a_ix, a_id);
  Serial.print(": ");
}

/// @brief 起動時の1台分の表示の先頭を出し, IDが範囲外なら a_invalid_text を表示する(そのIDには送らない).
/// @param a_valid IDが範囲内か.
/// @return IDが範囲内ならtrue.
inline bool mrd_servo_slot_print_id(const char *a_line_name, const char *a_proto, int a_ix, int a_id, bool a_valid,
                                    const char *a_invalid_text) {
  mrd_servo_slot_print(a_line_name, a_proto, a_ix, a_id);
  if (!a_valid) {
    Serial.println(a_invalid_text);
  }
  return a_valid;
}

/// @brief 返信を使わないプロトコル用. 範囲外のIDを起動時に "UART_L XXX [i] ID n is out of range (a-b), ignored." と表示する.
/// @param a_range 範囲の表示("1-50"など).
inline void mrd_servo_id_ignored_print(const char *a_line_name, const char *a_proto, int a_ix, int a_id,
                                       const char *a_range) {
  mrd_servo_slot_name_print(a_line_name, a_proto, a_ix, a_id);
  Serial.print(" is out of range (");
  Serial.print(a_range);
  Serial.println("), ignored.");
}

/// @brief 起動時の確認を, 成功するまで最大 MRD_SERVO_BOOT_RETRY 回行う.
/// @param a_try 1回分の確認(成功ならtrueを返す).
/// @return 成功したらtrue.
template <class F>
bool mrd_servo_boot_try(F a_try) {
  bool ok_tmp = false;
  for (int k = 0; k < MRD_SERVO_BOOT_RETRY && !ok_tmp; k++) {
    ok_tmp = a_try();
  }
  return ok_tmp;
}

/// @brief 通信速度がサーボで設定できる値かを確認し, 違えば警告を表示する.
/// @param a_line_name 系統名.
/// @param a_proto プロトコル名.
/// @param a_baud 確認する通信速度bps.
/// @param a_bauds 設定できる通信速度の一覧.
/// @param a_num 一覧の数.
/// @param a_hint 警告の後半(" bps is not ..." に続く案内).
/// @return 設定できる値ならtrue.
inline bool mrd_servo_baud_ck(const char *a_line_name, const char *a_proto, unsigned long a_baud,
                              const unsigned long *a_bauds, size_t a_num, const char *a_hint) {
  for (size_t i = 0; i < a_num; i++) {
    if (a_bauds[i] == a_baud) {
      return true;
    }
  }
  Serial.print("UART_");
  Serial.print(a_line_name);
  Serial.print(" ");
  Serial.print(a_proto);
  Serial.print(": ");
  Serial.print(a_baud);
  Serial.println(a_hint);
  return false;
}

//------------------------------------------------------------------------------------
//  4.3 系統の状態と参照
//------------------------------------------------------------------------------------

#define MRD_SERVO_TORQUE_REFRESH_FRAMES 20 // トルク状態を変化がなくても送り直す間隔(フレーム数)
                                           // サーボの保護機能(過負荷・過熱等)でトルクが切れても復帰させるため

// 通信不能のサーボ(m_stat != 0. SERVO_LOST_ERR_WAIT 回続けてエラー)は, このフレーム数に1回だけ問い合わせる.
// 応答しないサーボは1回ごとに返信待ち(SERVO_TIMEOUT_x)を使い切るため, 毎フレームだと10msのフレームに収まらない.
// 問い合わせないフレームは前回の値とエラー状態のまま. 返信のないパケット(SyncWrite等)は毎フレーム送る.
// 1にすると毎フレーム問い合わせる.
#ifndef MRD_SERVO_LOST_POLL_FRAMES
#define MRD_SERVO_LOST_POLL_FRAMES 10
#endif

/// @brief 1系統分のサーボの状態のうち, フレームをまたいで保持するもの.
struct MrdServoLineState {
  int8_t m_torque[MRD_SERVO_SLOTS]; // 各サーボに最後に送ったトルク状態(-1:不明, 0:OFF, 1:ON). 不明なら次のフレームで送る
  uint8_t m_torque_refresh = 0;     // トルク状態を送り直すまでのフレーム数のカウンタ
  uint8_t m_read_cursor = 0;        // 現在位置を順番に読む場合の次の位置(サーボのインデックス)
  uint8_t m_read_cursor_sub = 0;    // FEETECHのSTS/SCS混在時, SCSを順番に読む次の位置(STSは m_read_cursor)
  uint8_t m_send_cursor = 0;        // 目標位置を順番に送る場合の次の位置(サーボのインデックス)
  uint8_t m_series_turn = 0;        // FEETECHのSTS/SCS混在時, 次に読む系列(0:STS, 1:SCS)
  uint8_t m_retry_cursor = 0;       // DYNAMIXEL 2.0で, SyncReadから外したサーボを個別に読む次の位置

  void reset() {
    for (int i = 0; i < MRD_SERVO_SLOTS; i++) {
      m_torque[i] = -1;
    }
    m_torque_refresh = 0;
    m_read_cursor = 0;
    m_read_cursor_sub = 0;
    m_send_cursor = 0;
    m_series_turn = 0;
    m_retry_cursor = 0;
  }

  /// @brief 1フレームに1回呼び, 全サーボへトルク状態を送り直すフレームならtrueを返す.
  bool torque_tick() {
    if (++m_torque_refresh >= MRD_SERVO_TORQUE_REFRESH_FRAMES) {
      m_torque_refresh = 0;
      return true;
    }
    return false;
  }
};

/// @brief 各プロトコルのサーボ1系統分のクラス(XxxHalfDuplexClass)の共通部分. UART, 通信速度, 状態を持つ.
///        継承して使う(virtual なし).
class MrdServoLineClass {
public:
  /// @param a_uart 使用する半二重UART.
  /// @param a_baud 通信速度bps(サーボの設定に合わせる).
  MrdServoLineClass(MrdHalfDuplexUart &a_uart, unsigned long a_baud) : m_uart(a_uart), m_baud(a_baud) {}

  /// @brief 通信速度を設定し直す(起動時に EEPROM の設定を反映するため). begin() の前に呼ぶ.
  void set_baud_cfg(unsigned long a_baud) { m_baud = a_baud; }

  /// @brief 半二重UART(並行送受信用).
  MrdHalfDuplexUart &uart() { return m_uart; }

  /// @brief 通信速度bps.
  unsigned long baud() const { return m_baud; }

  /// @brief フレームをまたいで保持する状態(トルク状態の記憶, 順番に読むサーボの位置等).
  MrdServoLineState m_state;

protected:
  MrdHalfDuplexUart &m_uart;
  unsigned long m_baud;
};

/// @brief ServoParamのうち1系統分の参照をまとめたもの.
struct MrdServoLineRef {
  MrdHalfDuplexUart *m_uart; // この系統の半二重UART
  MrdServoLineState *m_st;   // この系統のプロトコル層が保持する状態
  const int *m_mount;        // 通常の処理をするスロット(パラメータ系コマンド等のスロットは除く)
  const int *m_type;
  const int *m_id;
  const int *m_cw;
  const float *m_trim;
  float *m_tgt;
  const float *m_tgt_past;
  int *m_err;
  uint16_t *m_stat;
  const short *m_meridim; // この系統のMeridim配列の先頭(コマンドは[i*2])
  UartLine m_line;        // 系統(L or R). mrd_servo_prm の添字にも使う
  bool *m_angle_read;     // 実角度を一度でも読めたか(main.cpp [7-2] の起動直後の処理で使う)

  /// @brief サーボのトルクONが指示されているか(コマンドの下位8bitが1).
  bool is_on(int a_ix) const { return mrd_servo_cmd_is_on(m_meridim[a_ix * 2]); }

  /// @brief トルク状態を送る必要があるかを判定する. 送る場合は a_want に送る値(0/1)を入れる.
  ///        送ったら m_st->m_torque[a_ix] = a_want で記憶する.
  /// @param a_ix サーボのインデックス.
  /// @param a_refresh 全サーボへ送り直すフレームか(MrdServoLineState::torque_tick()).
  bool torque_due(int a_ix, bool a_refresh, int8_t &a_want) const {
    a_want = is_on(a_ix) ? 1 : 0;
    return a_refresh || m_st->m_torque[a_ix] != a_want;
  }

  /// @brief このフレームでサーボに返信を求めてよいか.
  ///        通信不能のサーボ(m_stat != 0)は MRD_SERVO_LOST_POLL_FRAMES フレームに1回だけ.
  ///        複数台が同じフレームに重ならないよう, スロット番号でずらす.
  bool read_due(int a_ix) const {
    return m_stat[a_ix] == 0 || MRD_SERVO_LOST_POLL_FRAMES <= 1 ||
           (mrd_servo_frame + uint32_t(a_ix)) % uint32_t(MRD_SERVO_LOST_POLL_FRAMES > 1 ? MRD_SERVO_LOST_POLL_FRAMES : 1) == 0;
  }

  /// @brief a_ix より後ろで, 次に処理するスロットを探す.
  /// @return スロット番号. なければ a_num 以上.
  int next_mounted(int a_ix, int a_num) const {
    do {
      a_ix++;
    } while (a_ix < a_num && !m_mount[a_ix]);
    return a_ix;
  }
};

/// @brief トルク状態を送るサーボごとに a_put(スロット, 送る値0/1) を呼ぶ.
///        対象はON/OFFが変わったサーボで, 定期的な送り直しのフレームでは全サーボ.
///        a_put が true を返した(パケットに入れた)サーボは, その値を記憶する.
/// @return パケットに入れたサーボの数.
template <class F>
int mrd_servo_torque_each(const MrdServoLineRef &a_ln, int a_num, F a_put) {
  const bool refresh_tmp = a_ln.m_st->torque_tick();
  int cnt_tmp = 0;
  for (int i = 0; i < a_num; i++) {
    int8_t want_tmp;
    if (a_ln.m_mount[i] && a_ln.torque_due(i, refresh_tmp, want_tmp) && a_put(i, want_tmp)) {
      a_ln.m_st->m_torque[i] = want_tmp;
      cnt_tmp++;
    }
  }
  return cnt_tmp;
}

/// @brief 系統の参照を作る.
/// @param a_line 系統(L or R).
/// @param a_type サーボの種類.
/// @param a_uart この系統の半二重UART.
/// @param a_st この系統のプロトコル層が保持する状態.
/// @param a_meridim Meridimデータの参照.
/// @param a_sv サーボパラメータ.
MrdServoLineRef mrd_servo_line_ref(UartLine a_line, int a_type, MrdHalfDuplexUart &a_uart, MrdServoLineState &a_st,
                                   Meridim90Union &a_meridim, ServoParam &a_sv) {
  const int *mount_tmp = mrd_servo_line_mount(a_line, a_type, a_sv); // パラメータ系コマンド等のスロットを除く
  if (a_line == L) {
    return {&a_uart, &a_st, mount_tmp, a_sv.m_ixl_type, a_sv.m_ixl_id, a_sv.m_ixl_cw, a_sv.m_ixl_trim, a_sv.m_ixl_tgt,
            a_sv.m_ixl_tgt_past, a_sv.m_ixl_err, a_sv.m_ixl_stat, &a_meridim.sval[MRD_L_ORIGIDX], L,
            a_sv.m_ixl_angle_read};
  }
  return {&a_uart, &a_st, mount_tmp, a_sv.m_ixr_type, a_sv.m_ixr_id, a_sv.m_ixr_cw, a_sv.m_ixr_trim, a_sv.m_ixr_tgt,
          a_sv.m_ixr_tgt_past, a_sv.m_ixr_err, a_sv.m_ixr_stat, &a_meridim.sval[MRD_R_ORIGIDX], R,
          a_sv.m_ixr_angle_read};
}

/// @brief 現在位置の読み取り結果を反映する.
/// @param a_ln 系統の参照.
/// @param a_ix サーボのインデックス.
/// @param a_ok 現在位置を読み取れたか.
/// @param a_degree 読み取った角度(degree). a_okがfalseなら使わない.
void mrd_servo_read_apply(const MrdServoLineRef &a_ln, int a_ix, bool a_ok, float a_degree) {
  if (a_ok) {
    a_ln.m_tgt[a_ix] = a_degree;
    a_ln.m_err[a_ix] = 0;
    a_ln.m_stat[a_ix] = 0;
    a_ln.m_angle_read[a_ix] = true;
    return;
  }
  a_ln.m_tgt[a_ix] = a_ln.m_tgt_past[a_ix]; // 返信を受け取れなかった場合は前回の値
  a_ln.m_st->m_torque[a_ix] = -1;           // 再起動していてもトルク状態を送り直せるよう不明にする
  a_ln.m_err[a_ix]++;
  if (a_ln.m_err[a_ix] >= SERVO_LOST_ERR_WAIT) { // 一定以上の連続エラーで通信不能とみなす
    a_ln.m_err[a_ix] = SERVO_LOST_ERR_WAIT;
    a_ln.m_stat[a_ix] = 1;
  }
}

/// @brief このフレームで現在位置を読まないサーボの値を前回の値にする(エラー数は変えない).
inline void mrd_servo_past_keep(const MrdServoLineRef &a_ln, int a_ix) {
  a_ln.m_tgt[a_ix] = a_ln.m_tgt_past[a_ix];
}

/// @brief 1フレームに処理するサーボを選ぶ(1フレームの台数を絞り, 超える分は次のフレームで続きを処理する).
///        対象は a_pick(スロット) が true のサーボ. そのうち a_force(スロット) が true のサーボ(トルクを切り替える等)は
///        台数に数えず必ず選ぶ. 残りは a_cursor の位置から順に最大 a_max 台を選び, a_cursor を最後に選んだ次へ進める.
///        a_max が0なら a_force のサーボだけを選び, a_cursor は進めない.
/// @param a_sel 結果(選んだサーボがtrue). 要素数は a_num.
/// @param a_cursor 前回の続きの位置(フレームをまたいで保持する. MrdServoLineState).
/// @return 選んだサーボの数.
template <class P, class F>
int mrd_servo_pick_turn(bool *a_sel, uint8_t &a_cursor, int a_num, int a_max, P a_pick, F a_force) {
  int cnt_tmp = 0;
  for (int i = 0; i < a_num; i++) {
    a_sel[i] = a_pick(i) && a_force(i);
    cnt_tmp += a_sel[i] ? 1 : 0;
  }
  if (a_num <= 0) {
    return cnt_tmp;
  }
  const int start_tmp = a_cursor % a_num;
  int left_tmp = a_max;
  for (int n = 0; n < a_num && left_tmp > 0; n++) {
    const int ix_tmp = (start_tmp + n) % a_num;
    if (a_sel[ix_tmp] || !a_pick(ix_tmp)) {
      continue;
    }
    a_sel[ix_tmp] = true;
    left_tmp--;
    cnt_tmp++;
    a_cursor = uint8_t((ix_tmp + 1) % a_num);
  }
  return cnt_tmp;
}

/// @brief このフレームで現在位置を読むサーボを, 前回の続きから最大 a_max 台選ぶ(mrd_servo_pick_turn).
///        対象はマウントされ, このフレームに問い合わせてよい(MrdServoLineRef::read_due)うえで a_pick(スロット) が true のサーボ.
///        a_force(スロット) が true のサーボは台数に数えず必ず選ぶ. 選ばなかったサーボは前回の値にする(エラー状態は変えない).
/// @param a_max 台数(0:a_force のサーボのみ. 読まないフレーム等).
template <class P, class F>
void mrd_servo_pick_reads(const MrdServoLineRef &a_ln, bool *a_sel, uint8_t &a_cursor, int a_num, int a_max, P a_pick,
                          F a_force) {
  mrd_servo_pick_turn(
      a_sel, a_cursor, a_num, a_max, [&](int a_ix) { return a_ln.m_mount[a_ix] && a_ln.read_due(a_ix) && a_pick(a_ix); },
      a_force);
  for (int i = 0; i < a_num; i++) {
    if (a_ln.m_mount[i] && !a_sel[i]) {
      mrd_servo_past_keep(a_ln, i);
    }
  }
}

/// @brief mrd_servo_pick_reads の, 必ず選ぶサーボがない場合.
template <class P>
void mrd_servo_pick_reads(const MrdServoLineRef &a_ln, bool *a_sel, uint8_t &a_cursor, int a_num, int a_max, P a_pick) {
  mrd_servo_pick_reads(a_ln, a_sel, a_cursor, a_num, a_max, a_pick, [](int) { return false; });
}

/// @brief このフレームで目標位置を送るサーボを, 前回の続きから最大 a_max 台選ぶ(SyncWrite等の返信がないパケット用).
///        対象はマウントされ, トルクONの指示で, a_use(スロット) が true のサーボ.
///        これからトルクONにするサーボ(最後に送ったトルク状態がONでない)は, 古い目標位置へ動かないよう台数に数えず必ず選ぶ.
///        トルク状態を送るパケットが m_torque を書き換える前に呼ぶ.
/// @param a_max 台数(1以上として扱う).
template <class U>
void mrd_servo_pick_sends(const MrdServoLineRef &a_ln, bool *a_sel, int a_num, int a_max, U a_use) {
  mrd_servo_pick_turn(
      a_sel, a_ln.m_st->m_send_cursor, a_num, max(a_max, 1),
      [&](int a_ix) { return a_ln.m_mount[a_ix] && a_ln.is_on(a_ix) && a_use(a_ix); },
      [&](int a_ix) { return a_ln.m_st->m_torque[a_ix] != 1; });
}

/// @brief a_ix より後ろで, a_sel が true のスロットを探す.
/// @return スロット番号. なければ a_num 以上.
inline int mrd_servo_next_sel(const bool *a_sel, int a_ix, int a_num) {
  do {
    a_ix++;
  } while (a_ix < a_num && !a_sel[a_ix]);
  return a_ix;
}

/// @brief 全サーボの値を前回の値にする(現在位置を1台も読まないフレーム).
inline void mrd_servo_past_keep_all(const MrdServoLineRef &a_ln, int a_num) {
  for (int i = 0; i < a_num; i++) {
    if (a_ln.m_mount[i]) {
      mrd_servo_past_keep(a_ln, i);
    }
  }
}

/// @brief 1回の送受信を準備する. 指定しない項目(m_hold_us, m_framed)は既定値になる.
inline void mrd_servo_xfer(MrdHduartXfer &a_x, MrdHalfDuplexUart *a_uart, const uint8_t *a_tx, size_t a_tx_len,
                           uint8_t *a_rx, size_t a_rx_len, unsigned long a_timeout_ms = 0) {
  a_x.m_uart = a_uart;
  a_x.m_tx = a_tx;
  a_x.m_tx_len = a_tx_len;
  a_x.m_rx = a_rx;
  a_x.m_rx_len = a_rx_len;
  a_x.m_timeout_ms = a_timeout_ms;
}

/// @brief 複数台に同じアドレスへ書くパケット(FUTABAのロングパケット, FEETECH/DYNAMIXEL 1.0のSyncWrite)を組み立てる.
///        形式は ヘッダ7バイト(m_buf[0..6]) + {ID, DATA x m_data_len} x m_cnt + チェックサム1バイト.
///        start(アドレス, 1台あたりのデータ数) の後, add(ID) が返す領域にデータを書き, 最後に finish() を呼ぶ.
/// @tparam P ヘッダとチェックサムの形式. P::start(buf, アドレス, データ数) でヘッダを書き,
///           P::finish(buf, 台数, データ数, パケット長) で台数(長さ)とチェックサムを書く.
template <class P>
struct MrdServoMultiPacket {
  uint8_t m_buf[MRD_HDUART_TX_MAX];
  uint8_t m_data_len = 0; // 1台あたりのデータ数
  uint8_t m_cnt = 0;      // 追加したサーボ数
  size_t m_len = 0;       // finish()後のパケット長(0:送信するものなし)

  void start(uint8_t a_addr, uint8_t a_data_len) {
    P::start(m_buf, a_addr, a_data_len);
    m_data_len = a_data_len;
    m_cnt = 0;
    m_len = 0;
  }

  /// @brief サーボを1台追加する.
  /// @return データの書き込み先. バッファに入りきらない場合はnullptr.
  uint8_t *add(uint8_t a_id) {
    const size_t pos_tmp = 7 + m_cnt * (m_data_len + 1);
    if (pos_tmp + m_data_len + 1 + 1 > sizeof(m_buf)) {
      return nullptr;
    }
    m_buf[pos_tmp] = a_id;
    m_cnt++;
    return &m_buf[pos_tmp + 1];
  }

  /// @brief 台数(長さ)とチェックサムを確定する.
  /// @return パケット長. サーボが1台もなければ0.
  size_t finish() {
    if (m_cnt == 0) {
      m_len = 0;
      return 0;
    }
    m_len = 7 + m_cnt * (m_data_len + 1) + 1;
    P::finish(m_buf, m_cnt, m_data_len, m_len);
    return m_len;
  }
};

/// @brief トルクのパケット(1台1バイト)を作る. 対象は mrd_servo_torque_each と同じ.
///        a_sendable(スロット) が false のサーボ(範囲外のID等)は入れない.
/// @return パケット長(対象のサーボがなければ0).
template <class Pkt, class F>
size_t mrd_servo_torque_pkt(Pkt &a_pkt, const MrdServoLineRef &a_ln, int a_num, uint8_t a_addr, F a_sendable) {
  a_pkt.start(a_addr, 1);
  mrd_servo_torque_each(a_ln, a_num, [&](int a_ix, int8_t a_want) {
    uint8_t *slot_tmp = a_sendable(a_ix) ? a_pkt.add(a_ln.m_id[a_ix]) : nullptr;
    if (slot_tmp != nullptr) {
      *slot_tmp = a_want;
    }
    return slot_tmp != nullptr;
  });
  return a_pkt.finish();
}

/// @brief 目標位置のパケットを作る(トルクONのサーボのみ). a_use(スロット) が false のサーボは入れず,
///        入れたサーボは a_fill(スロット, データの書き込み先) でデータを書く.
/// @return パケット長(対象のサーボがなければ0).
template <class Pkt, class U, class F>
size_t mrd_servo_goal_pkt(Pkt &a_pkt, const MrdServoLineRef &a_ln, int a_num, uint8_t a_addr, uint8_t a_data_len,
                          U a_use, F a_fill) {
  a_pkt.start(a_addr, a_data_len);
  for (int i = 0; i < a_num; i++) {
    if (!a_ln.m_mount[i] || !a_ln.is_on(i) || !a_use(i)) {
      continue;
    }
    uint8_t *slot_tmp = a_pkt.add(a_ln.m_id[i]);
    if (slot_tmp == nullptr) {
      continue;
    }
    a_fill(i, slot_tmp);
  }
  return a_pkt.finish();
}

//------------------------------------------------------------------------------------
//  4.4 パラメータ系コマンドの値 (レジスタの値 ⇔ VAL)
//------------------------------------------------------------------------------------

/// @brief レジスタの値の符号の形式.
enum MrdPrmSign : uint8_t {
  PRM_UNSIGNED, // 符号なし
  PRM_SIGNED,   // 2の補数(バイト数に応じて)
  PRM_BIT15,    // bit15が符号, 残りが大きさ(FEETECH STSの位置・速度・電流)
  PRM_BIT11,    // bit11が符号, 残りが大きさ(FEETECH STSの位置オフセット)
  PRM_BIT10     // bit10が符号(CW), 残りが大きさ(DYNAMIXEL 1.0の速度)
};

/// @brief レジスタの値とVALの換算の種類.
enum MrdPrmConv : uint8_t {
  PRM_RAW,        // VAL = レジスタの値
  PRM_SCALE,      // VAL = レジスタの値 x k
  PRM_POS,        // 角度(deg x100). Meridianのトリム・回転方向補正を通す(目標・現在角度)
  PRM_POS_NATIVE, // 角度(deg x100). サーボ自身の角度(トリム0, 回転方向+1で換算. 角度限界)
  PRM_BOOL        // レジスタの値が1なら1, それ以外は0(トルク状態)
};

/// @brief パラメータ系コマンド1つ分のレジスタの定義. m_len が0なら未対応.
struct MrdParamReg {
  uint16_t m_addr;
  uint8_t m_len;  // バイト数(0:未対応)
  uint8_t m_sign; // MrdPrmSign
  uint8_t m_conv; // MrdPrmConv
  float m_k;      // PRM_SCALE の倍率
  bool m_write;   // 書き込み(falseなら読み出し)
  bool m_eeprom;  // EEPROM領域(FEETECHはロックの解除と再ロックを行う)
  bool m_pair;    // 続くアドレスにも同じ値を書く(CW/CCWの不感帯など)

  constexpr MrdParamReg(uint16_t a_addr = 0, uint8_t a_len = 0, bool a_write = false, uint8_t a_conv = PRM_RAW,
                        float a_k = 1.0f, uint8_t a_sign = PRM_UNSIGNED, bool a_eeprom = false, bool a_pair = false)
      : m_addr(a_addr), m_len(a_len), m_sign(a_sign), m_conv(a_conv), m_k(a_k), m_write(a_write), m_eeprom(a_eeprom), m_pair(a_pair) {}
};

/// @brief レジスタの定義を作る(各プロトコルの対応表で使う. 引数は MrdParamReg のコンストラクタと同じ).
constexpr MrdParamReg mrd_prm_reg(uint16_t a_addr, uint8_t a_len, bool a_write, uint8_t a_conv = PRM_RAW,
                                  float a_k = 1.0f, uint8_t a_sign = PRM_UNSIGNED, bool a_eeprom = false,
                                  bool a_pair = false) {
  return MrdParamReg(a_addr, a_len, a_write, a_conv, a_k, a_sign, a_eeprom, a_pair);
}

/// @brief 符号ビットの形式(PRM_BIT15/11/10)の符号ビットの位置. それ以外は-1.
inline int mrd_prm_sign_bit(uint8_t a_sign) {
  return (a_sign == PRM_BIT15) ? 15 : (a_sign == PRM_BIT11) ? 11
                                  : (a_sign == PRM_BIT10)   ? 10
                                                            : -1;
}

/// @brief レジスタの値(リトルエンディアンで組み立てた値)を符号付きの整数にする.
inline long mrd_prm_decode(uint32_t a_raw, uint8_t a_len, uint8_t a_sign) {
  if (a_sign == PRM_SIGNED) {
    return (a_len == 1) ? long(int8_t(a_raw)) : (a_len == 2) ? long(int16_t(a_raw))
                                                             : long(int32_t(a_raw));
  }
  const int bit_tmp = mrd_prm_sign_bit(a_sign);
  if (bit_tmp < 0) {
    return long(a_raw);
  }
  const uint32_t mag_tmp = a_raw & ((1u << bit_tmp) - 1); // 符号ビットより下が大きさ
  return (a_raw & (1u << bit_tmp)) ? -long(mag_tmp) : long(mag_tmp);
}

/// @brief 符号付きの整数をレジスタの値にする(mrd_prm_decode の逆).
inline uint32_t mrd_prm_encode(long a_val, uint8_t a_sign) {
  const int bit_tmp = mrd_prm_sign_bit(a_sign);
  if (bit_tmp < 0) {
    return uint32_t(a_val);
  }
  const uint32_t mask_tmp = (1u << bit_tmp) - 1;
  return (a_val < 0) ? ((1u << bit_tmp) | (uint32_t(-a_val) & mask_tmp)) : (uint32_t(a_val) & mask_tmp);
}

/// @brief レジスタの値(符号を付ける前)が, レジスタの幅(byte数)と符号の形式で表せるか.
inline bool mrd_prm_fits(long a_raw, uint8_t a_len, uint8_t a_sign) {
  const int bit_tmp = mrd_prm_sign_bit(a_sign);
  if (bit_tmp >= 0) { // 符号ビットの形式は, 大きさが符号ビットより下に収まればよい
    return labs(a_raw) < (1L << bit_tmp);
  }
  if (a_len >= 4) {
    return a_sign == PRM_SIGNED || a_raw >= 0;
  }
  const long span_tmp = 1L << (8 * a_len);
  return (a_sign == PRM_SIGNED) ? (a_raw >= -span_tmp / 2 && a_raw < span_tmp / 2) : (a_raw >= 0 && a_raw < span_tmp);
}

/// @brief 結果をVALの範囲に収める(エラー値と重ならないよう -32765 以上にする).
inline int16_t mrd_prm_clamp(long a_val) { return int16_t(constrain(a_val, -32765L, 32767L)); }

// 車輪(bit13)の速度の単位は VAL 1 = 0.01rpm (DYNAMIXEL 2.0 の rpm 基準に合わせる). 正の向きは角度と同じ.
/// @brief 車輪の速度のVALを rpm にする.
inline float mrd_wheel_rpm(int16_t a_val) { return a_val * 0.01f; }

/// @brief rpm を車輪の速度のVAL(0.01rpm)にする(結果の範囲に収める).
inline int16_t mrd_wheel_val(float a_rpm) { return mrd_prm_clamp(lroundf(a_rpm * 100.0f)); }

/// @brief バイト列(LE)から値を組み立てる.
inline uint32_t mrd_prm_le_get(const uint8_t *a_buf, uint8_t a_len) {
  uint32_t v_tmp = 0;
  for (int i = a_len - 1; i >= 0; i--) {
    v_tmp = (v_tmp << 8) | a_buf[i];
  }
  return v_tmp;
}

/// @brief 値をバイト列(LE)にする.
inline void mrd_prm_le_put(uint8_t *a_buf, uint32_t a_val, uint8_t a_len) {
  for (int i = 0; i < a_len; i++) {
    a_buf[i] = (a_val >> (8 * i)) & 0xFF;
  }
}

//------------------------------------------------------------------------------------
//  4.5 パラメータ系コマンドの実行
//------------------------------------------------------------------------------------

/// @brief パラメータ系コマンド1件分の処理の共通部分. 各プロトコルは継承して次の関数を作る.
///          begin(ln, ix, cmd, val) : 対応表から手順を決める(通信しない場合は finish() で結果を決めて終える)
///          begin_wheel(ln, ix, 速度): 車輪の手順を決める(対応しないプロトコルは作らず, 下の既定で未対応になる)
///          next(x)                  : 次の送受信を準備する(なければfalse)
///          complete(x)              : 送受信の結果を反映する
///        テンプレート(MrdParamLineStepper<Op>)から呼ぶため virtual にはせず, 同じ名前の関数で置き換える.
class MrdParamOpBase {
public:
  int16_t result() const { return m_result; }

  /// @brief 車輪に対応しないプロトコルの begin_wheel (未対応で終える).
  void begin_wheel(const MrdServoLineRef &a_ln, int a_ix, int16_t a_speed) {
    tgt(a_ln, a_ix, a_speed);
    finish(MRD_PRM_NA);
  }

protected:
  /// @brief 対象のサーボを記憶する(各プロトコルの begin()/begin_wheel() の最初に呼ぶ).
  ///        書き込みの成功では値をそのまま返すため, 値もエラー値と重ならない範囲に収める.
  void tgt(const MrdServoLineRef &a_ln, int a_ix, int16_t a_val) {
    m_ln = &a_ln;
    m_ix = a_ix;
    m_val = mrd_prm_clamp(a_val);
  }
  uint8_t id() const { return uint8_t(m_ln->m_id[m_ix]); }

  /// @brief 結果を決めて終える.
  void finish(int16_t a_result) {
    m_result = a_result;
    m_step = 0xFF;
  }
  bool finished() const { return m_step == 0xFF; }

  /// @brief 対応表のレジスタを使う. 未対応(m_len=0), またはレジスタに収まらない値は送らずに未対応で終える.
  /// @return 続けて送受信するならtrue.
  bool adopt_reg(const MrdParamReg &a_reg) {
    m_reg = a_reg;
    if (m_reg.m_len == 0 || !write_val_ok()) {
      finish(MRD_PRM_NA);
      return false;
    }
    return true;
  }

  /// @brief 返信がない(a_ok=false)か, サーボがエラーを返したとして終える. 車輪の手順(a_wheel)ならトルク状態を不明にする.
  void fail(bool a_ok, bool a_wheel) {
    if (a_wheel) {
      m_ln->m_st->m_torque[m_ix] = -1;
    }
    finish(!a_ok ? MRD_PRM_NO_REPLY : MRD_PRM_SERVO_ERR);
  }

  /// @brief 角度(deg)をVAL(deg x100)にする.
  static int16_t deg_to_val(float a_deg) { return mrd_prm_clamp(lroundf(a_deg * 100.0f)); }

  /// @brief レジスタの値(符号を解いた値)をVALにする. 角度は位置値の尺度 m_scale で換算する.
  int16_t to_val(long a_raw) const {
    switch (m_reg.m_conv) {
    case PRM_POS:
      return deg_to_val(mrd_servo_scale_pos2deg(int(a_raw), m_ln->m_trim[m_ix], m_ln->m_cw[m_ix], m_scale));
    case PRM_POS_NATIVE:
      return deg_to_val(mrd_servo_scale_pos2deg(int(a_raw), 0.0f, 1, m_scale));
    case PRM_SCALE:
      return mrd_prm_clamp(lroundf(float(a_raw) * m_reg.m_k));
    case PRM_BOOL:
      return (a_raw == 1) ? 1 : 0;
    default:
      return mrd_prm_clamp(a_raw);
    }
  }

  /// @brief 書き込む値がレジスタの幅と符号に収まるか(読み出しは常にtrue). 収まらない値は送らない(未対応を返す).
  bool write_val_ok() const { return !m_reg.m_write || mrd_prm_fits(to_raw(), m_reg.m_len, m_reg.m_sign); }

  /// @brief 受け取ったVALをレジスタの値(符号を付ける前の値)にする(to_val の逆).
  long to_raw() const {
    switch (m_reg.m_conv) {
    case PRM_POS:
      return mrd_servo_scale_deg2pos(m_val * 0.01f, m_ln->m_trim[m_ix], m_ln->m_cw[m_ix], m_scale);
    case PRM_POS_NATIVE:
      return mrd_servo_scale_deg2pos(m_val * 0.01f, 0.0f, 1, m_scale);
    case PRM_SCALE:
      return (m_reg.m_k != 0.0f) ? lroundf(float(m_val) / m_reg.m_k) : long(m_val);
    default:
      return m_val;
    }
  }

  /// @brief 車輪の処理でトルクONを送る必要があるか(状態が不明かOFFのとき, または通常の処理と同じ送り直しの間隔).
  bool wheel_needs_torque() const { return m_ln->m_st->m_torque[m_ix] != 1 || m_ln->m_st->m_torque_refresh == 0; }

  int16_t m_result = MRD_PRM_NA;
  uint8_t m_step = 0; // プロトコルごとの手順の位置(0xFF:終了)
  const MrdServoLineRef *m_ln = nullptr;
  int m_ix = 0;
  int16_t m_val = 0;                                       // 受け取ったVAL(車輪は速度0.01rpm)
  MrdParamReg m_reg;                                       // 対応表のレジスタ
  MrdPosScale m_scale = {1.0f, 0.0f, -32768.0f, 32767.0f}; // 角度の換算に使う位置値の尺度
};

/// @brief パラメータ系コマンドに対応するステッパーの共通部分.
///        各プロトコルのステッパーは通常の処理を next_main()/complete_main() に書く. それが終わった後に,
///        実行待ちのスロット(パラメータ系コマンドは変わったフレームだけ, 車輪は毎フレーム)を1件ずつ Op で処理する.
/// @tparam Op 1件分の処理(MrdParamOpBase を継承したクラス).
template <class Op>
class MrdParamLineStepper : public MrdLineStepper {
public:
  /// @param a_ln 系統の参照.
  /// @param a_all_mount パラメータ系コマンドのスロットを除かないマウント状態(パラメータ系コマンドの実行対象).
  /// @param a_num 処理するサーボ数.
  MrdParamLineStepper(const MrdServoLineRef &a_ln, const int *a_all_mount, int a_num)
      : m_ln(a_ln), m_num(min(a_num, MRD_SERVO_SLOTS)), m_prm_mount(a_all_mount) {}

  bool next(MrdHduartXfer &a_x) override {
    if (!m_prm_phase) {
      if (next_main(a_x)) {
        return true;
      }
      m_prm_phase = true; // 通常の処理が終わったのでパラメータ系コマンドへ
    }
    for (;;) {
      if (m_prm_busy && m_op.next(a_x)) {
        return true; // 実行中の1件の次の送受信
      }
      if (m_prm_busy) {
        finish_slot(); // 実行中の1件が終わった
      }
      if (!start_next_slot()) {
        return false; // 実行待ちのスロットはもうない
      }
    }
  }

  void complete(const MrdHduartXfer &a_x) override {
    if (m_prm_phase) {
      m_op.complete(a_x);
    } else {
      complete_main(a_x);
    }
  }

protected:
  virtual bool next_main(MrdHduartXfer &a_x) = 0;
  virtual void complete_main(const MrdHduartXfer &a_x) = 0;

  MrdServoLineRef m_ln; // 系統の参照(Op が処理中に参照する)
  int m_num;            // 処理するサーボ数

private:
  MrdServoParamSlot &slot(int a_ix) { return mrd_servo_prm[m_ln.m_line][a_ix]; }

  /// @brief 結果をスロットに記録する.
  void finish_slot() {
    slot(m_prm_ix).m_result = m_op.result();
    slot(m_prm_ix).m_due = false;
    m_prm_busy = false;
  }

  /// @brief 次の実行待ちのスロットを探して1件分の処理を始める.
  /// @return 始めたらtrue. もうなければfalse.
  bool start_next_slot() {
    do {
      m_prm_ix++;
    } while (m_prm_ix < m_num && !(m_prm_mount[m_prm_ix] && slot(m_prm_ix).m_due));
    if (m_prm_ix >= m_num) {
      return false;
    }
    m_op = Op();
    const MrdServoParamSlot &s_tmp = slot(m_prm_ix);
    if (s_tmp.m_mode == MRD_SLOT_WHEEL) {
      m_op.begin_wheel(m_ln, m_prm_ix, s_tmp.m_val);
    } else {
      m_op.begin(m_ln, m_prm_ix, s_tmp.m_cmd, s_tmp.m_val);
    }
    m_prm_busy = true;
    return true;
  }

  const int *m_prm_mount;
  int m_prm_ix = -1;        // 処理中のスロット
  bool m_prm_phase = false; // 通常の処理を終えてパラメータ系コマンドを処理中か
  bool m_prm_busy = false;  // 1件分を処理中か
  Op m_op;
};

#endif // __MERIDIAN_SERVO_BASE_H__
