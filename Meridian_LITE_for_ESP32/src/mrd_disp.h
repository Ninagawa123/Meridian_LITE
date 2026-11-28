#ifndef __MERIDIAN_MESSAGE_H__
#define __MERIDIAN_MESSAGE_H__

// ヘッダファイルの読み込み
#include "config.h"
#include "keys.h"
#include "main.h"
#include "mrd_util.h"

// ライブラリ導入
#include <WiFi.h>

//==================================================================================================
//  シリアルモニタ表示用の関数
//==================================================================================================

class MrdMsgHandler {
private:
  Stream &m_serial; // 出力先のシリアルの参照

public:
  // 出力先のStreamを受け取って保持する
  MrdMsgHandler(Stream &a_serial) : m_serial(a_serial) {}

  //------------------------------------------------------------------------------------
  //  起動時メッセージ
  //------------------------------------------------------------------------------------

  /// @brief コンデンサの充電待ちとして指定した時間だけ待ち, その間メッセージを表示する.
  /// @param a_ms 待つ時間(ms).
  void charging(int a_ms) {
    m_serial.print("Charging the capacitor.");
    for (int i = 0; i < a_ms; i++) {
      if (i % 100 == 0) { // 100msごとにピリオドを表示
        m_serial.print(".");
      }
      delay(1);
    }
    m_serial.println();
  }

  /// @brief バージョンと通信速度の設定を表示する.
  /// @param a_ver バージョン情報.
  /// @param a_pc_speed PCとのUSBシリアル通信速度.
  /// @param a_spi_speed SPIの通信速度.
  /// @param a_i2c0_speed I2C0の通信速度.
  void hello_lite_esp(const char *a_ver, int a_pc_speed, int a_spi_speed, int a_i2c0_speed) {
    m_serial.printf("\nHi, This is %s\n", a_ver);
    m_serial.printf("Set PC-USB %d bps\n", a_pc_speed);
    m_serial.printf("Set SPI0   %d bps\n", a_spi_speed);
    m_serial.printf("Set i2c0   %d bps\n", a_i2c0_speed);
  }

  /// @brief L/R系統のサーボの通信速度(bps)を表示する.
  /// @param a_servo_l L系統のサーボbps.
  /// @param a_servo_r R系統のサーボbps.
  void servo_bps_2lines(int a_servo_l, int a_servo_r) {
    m_serial.printf("Set UART_L %d bps\n", a_servo_l);
    m_serial.printf("Set UART_R %d bps\n", a_servo_r);
  }

  /// @brief 1系統のサーボIDを表示する(マウントなしは __).
  /// @param a_label 行の先頭に出すラベル.
  /// @param a_max 表示するスロット数.
  /// @param a_mount サーボのマウント状態を示す配列.
  /// @param a_id サーボIDの配列.
  void print_servo_ids(const char *a_label, int a_max, const int *a_mount, const int *a_id) {
    m_serial.print(a_label);
    for (int i = 0; i < a_max; i++) {
      if (a_mount[i] != 0) {
        m_serial.printf("%2d ", a_id[i]);
      } else {
        m_serial.print("__ ");
      }
    }
    m_serial.println();
  }

  /// @brief マウントされているサーボのIDを表示する.
  /// @param a_sv サーボパラメータの構造体.
  void servo_mounts_2lines(const ServoParam &a_sv) {
    print_servo_ids("UART_L Servos mounted: ", a_sv.m_num_max, a_sv.m_ixl_mount, a_sv.m_ixl_id);
    print_servo_ids("UART_R Servos mounted: ", a_sv.m_num_max, a_sv.m_ixr_mount, a_sv.m_ixr_id);
  }

  /// @brief WiFiの接続開始メッセージを表示する.
  /// @param a_ssid 接続先のSSID.
  void esp_wifi(const char *a_ssid) {
    m_serial.print("WiFi connecting to => ");
    m_serial.println(a_ssid);
  }

  /// @brief 系統のサーボの通信プロトコルを表示する.
  /// @param a_line 系統(L, R, C).
  /// @param a_servo_type サーボタイプ(ServoType).
  /// @return サーボタイプが1以上なら表示してtrue, 0以下ならfalseを返す.
  bool servo_protocol(UartLine a_line, int a_servo_type) {
    if (a_servo_type > 0) {
      m_serial.printf("Set UART_%s protocol : ", mrd_get_line_name(a_line));

      switch (a_servo_type) {
      case PWM_S:
        m_serial.print("single PWM");
        m_serial.println(" - used per slot (IXL_MT/IXR_MT), not as a line type.");
        break;
      case PCA9685:
        m_serial.print("I2C_PCA9685 to PWM");
        m_serial.println(" - used per slot (IXL_MT/IXR_MT), not as a line type.");
        break;
      case FTBRSX:
        m_serial.println("RS30x TTL(FUTABA)");
        break;
      case DXL1:
        m_serial.println("DYNAMIXEL Protocol 1.0(AX/RX/MX)");
        break;
      case DXL2:
        m_serial.println("DYNAMIXEL Protocol 2.0(X series)");
        break;
      case KOICS3:
        m_serial.println("ICS3.5/3.6(KONDO,KRS)");
        break;
      case KOPMX:
        m_serial.println("PMX(KONDO)");
        break;
      case JRXBUS:
        m_serial.println("XBUS(JR PROPO)");
        break;
      case FTCSTS:
      case FTCSCS:
        m_serial.println("STS/SCS(FEETECH)");
        break;
      case HTCHSR:
        m_serial.println("HSR(Hitec)");
        break;
      default:
        m_serial.println(" Not defined. ");
        break;
      }
      return true;
    }
    return false;
  }

  /// @brief WiFiの接続完了メッセージと, 送信先とESP32のIPアドレスを表示する.
  /// @param a_flg_fixed_ip 固定IPかどうか. true:固定IP, false:動的IP.
  void esp_ip(bool a_flg_fixed_ip) {
    m_serial.println("WiFi successfully connected."); // WiFi接続完了通知
    m_serial.print("PC's IP address target => "); // 送信先PCのIPアドレスの表示
    m_serial.println(WIFI_SEND_IP);
    // 実際に使っているアドレス(固定IPのときは WiFi.config() が効いたかが分かる)
    m_serial.print("ESP32's IP address => ");
    m_serial.print(WiFi.localIP());
    m_serial.println(a_flg_fixed_ip ? " (*Fixed)" : "");
  }

  /// @brief マウント設定したリモコンの種類を表示する.
  /// @param a_mount_pad リモコンの種類(PC, MERIMOTE, BLUERETRO, SBDBT, KRR5FH, WIIMOTE, WIIMOTE_C).
  void mounted_pad(int a_mount_pad) {
    m_serial.print("Pad Receiver mounted : ");
    switch (a_mount_pad) {
    case WIIMOTE:
      m_serial.println("Wiimote.");
      break;
    case MERIMOTE:
      m_serial.println("Merimote.");
      break;
    case BLUERETRO:
      m_serial.println("BlueRetro.");
      break;
    case SBDBT:
      m_serial.println("SBDBT.");
      break;
    case KRR5FH:
      m_serial.println(MOUNT_SERVO_TYPE_R == KOICS3 ? "KRC-5FH." : "KRC-5FH - needs ICS on UART_R, ignored.");
      break;
    case WIIMOTE_C:
      m_serial.println("Wiimote+Classic.");
      break;
    default:
      m_serial.println("None (PC).");
      break;
    }
    if (a_mount_pad == MERIMOTE || a_mount_pad == BLUERETRO || a_mount_pad == SBDBT || a_mount_pad == WIIMOTE_C) {
      m_serial.println("  This pad is not supported by LITE: the pad data from the PC is used.");
    }
  }

  /// @brief システムの動作開始メッセージを表示する.
  void flow_start_lite_esp() {
    m_serial.println();
    m_serial.println("-) Meridian -LITE- system on ESP32 now flows. (-");
  }

  //------------------------------------------------------------------------------------
  //  イベントメッセージ
  //------------------------------------------------------------------------------------

  /// @brief ボードの受信エラーとスキップの回数を表示する.
  /// @param a_disp 表示するか(MONITOR_ERR_ALL).
  /// @param a_err エラーデータの入った構造体.
  /// @return 表示した場合はtrueを返す.
  bool all_err(bool a_disp, const MrdErr &a_err) {
    if (!a_disp) {
      return false;
    }
    m_serial.printf("[ERR] pc>es:%d esSkp:%d\n", a_err.m_pc_esp, a_err.m_esp_skip);
    return true;
  }

  /// @brief エラーの出たサーボ(返信の MRD_ERR_l と同じ番号)が変わったときに表示する.
  /// @param a_code 100+i: L系統のスロットi, 200+i: R系統のスロットi, 0: なし(mrd_servo_errcode_make_lite).
  /// @param a_disp 表示するか(MONITOR_ERR_SERVO).
  /// @return 表示した場合はtrueを返す.
  bool servo_err(uint8_t a_code, bool a_disp) {
    static uint8_t past_code_tmp = 0;
    if (!a_disp || a_code == past_code_tmp) {
      return false;
    }
    past_code_tmp = a_code;
    if (a_code == 0) {
      m_serial.println("Servo error: none");
    } else {
      m_serial.printf("Servo error: %c%d\n", (a_code >= 200) ? 'R' : 'L', a_code % 100);
    }
    return true;
  }

  /// @brief 予想したシーケンス番号と実際に受信したシーケンス番号を表示する.
  /// @param a_seq_expect 予想したシーケンス番号.
  /// @param a_seq_rcvd 実際に受信したシーケンス番号.
  /// @param a_disp 表示するか(MONITOR_SEQ).
  /// @return 表示した場合はtrueを返す.
  bool seq_num(uint16_t a_seq_expect, uint16_t a_seq_rcvd, bool a_disp) {
    if (a_disp) {
      m_serial.printf("Seq ep/rv %u/%u\n", a_seq_expect, a_seq_rcvd);
      return true;
    }
    return false;
  }
};

// 表示用のインスタンス. このファイルが main.h を読み込むので, main.h ではなくここで定義する
MrdMsgHandler mrd_disp(Serial);

#endif // __MERIDIAN_MESSAGE_H__
