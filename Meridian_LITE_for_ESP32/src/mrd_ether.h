#ifndef __MERIDIAN_ETHER_H__
#define __MERIDIAN_ETHER_H__

// ヘッダファイルの読み込み
#include "config.h"
#include "keys.h"
#include "main.h"
#include "mrd_util.h"

// ライブラリ導入 (標準Ethernetライブラリ)
#include <Ethernet.h>
#include <EthernetUdp.h>
#include <SPI.h>

EthernetUDP udp_et;                     // Ethernet設定
static IPAddress mrd_ether_send_ip;     // 送信先(PC)のIP(ETHER_GATEWAY). このIPからのUDPだけを受け付ける

//==================================================================================================
// Ethernet 関連の処理
//==================================================================================================

/// @brief 16進数の1文字を数値にする.
/// @return 0-15. 16進数の文字でなければ -1.
int mrd_hex_digit(char a_c) {
  if (a_c >= '0' && a_c <= '9') {
    return a_c - '0';
  }
  if (a_c >= 'A' && a_c <= 'F') {
    return a_c - 'A' + 10;
  }
  if (a_c >= 'a' && a_c <= 'f') {
    return a_c - 'a' + 10;
  }
  return -1;
}

/// @brief MACアドレスの文字列("XX:XX:XX:XX:XX:XX". スペースとタブは無視)をバイト配列にする.
/// @param a_mac_str MACアドレスの文字列.
/// @param a_mac_bytes 6バイトの格納先.
/// @return 正しい形式ならtrue.
bool mrd_parse_mac_addr(const char *a_mac_str, byte *a_mac_bytes) {
  if (!a_mac_str || !a_mac_bytes) {
    return false;
  }
  int cnt_tmp = 0;             // 読んだ16進数の文字の数(1バイト=2文字, 6バイトで12文字)
  bool colon_read_tmp = false; // 直前のバイトの後の ':' を読んだか
  for (int i = 0; a_mac_str[i] != '\0'; i++) {
    const char c = a_mac_str[i];
    if (c == ' ' || c == '\t') {
      continue;
    }
    const bool colon_due_tmp = (cnt_tmp > 0 && cnt_tmp < 12 && cnt_tmp % 2 == 0); // 2文字ごとに ':' が1つ
    if (c == ':') {
      if (!colon_due_tmp || colon_read_tmp) {
        return false;
      }
      colon_read_tmp = true;
      continue;
    }
    const int v_tmp = mrd_hex_digit(c);
    if (v_tmp < 0 || cnt_tmp >= 12 || (colon_due_tmp && !colon_read_tmp)) {
      return false;
    }
    colon_read_tmp = false;
    if (cnt_tmp % 2 == 0) {
      a_mac_bytes[cnt_tmp / 2] = byte(v_tmp << 4);
    } else {
      a_mac_bytes[cnt_tmp / 2] |= byte(v_tmp);
    }
    cnt_tmp++;
  }
  return cnt_tmp == 12;
}

/// @brief IPアドレスの設定が正しいか確認する.
/// @param a_local_ip ローカルIP.
/// @param a_gateway ゲートウェイIP.
/// @param a_subnet サブネットマスク.
/// @param a_serial エラー出力用シリアル.
/// @return OKならtrue, NGならfalse.
bool mrd_validate_network_cfg(IPAddress a_local_ip, IPAddress a_gateway, IPAddress a_subnet, HardwareSerial &a_serial) {
  if (a_local_ip == IPAddress(0, 0, 0, 0) || a_gateway == IPAddress(0, 0, 0, 0) || a_subnet == IPAddress(0, 0, 0, 0)) {
    a_serial.println("ERROR: IP address, gateway or subnet mask is invalid (0.0.0.0)");
    return false;
  }
  // ローカルIPとゲートウェイが同じサブネットにあるかチェック(違っても警告だけ)
  for (int i = 0; i < 4; i++) {
    if ((a_local_ip[i] & a_subnet[i]) != (a_gateway[i] & a_subnet[i])) {
      a_serial.println("WARNING: Local IP and Gateway are not in the same network");
      break;
    }
  }
  return true;
}

/// @brief 文字列形式のIPアドレスをIPAddressオブジェクトに変換する. 数字の間のスペースとタブは無視する.
/// @param a_ip_str IPアドレス文字列(例 "192.168.1.1").
/// @param a_serial エラー出力用シリアル.
/// @return 成功時はIPAddressオブジェクト, 失敗時は IPAddress(0,0,0,0).
IPAddress mrd_parse_ip_addr(const char *a_ip_str, HardwareSerial &a_serial) {
  uint8_t octets_tmp[4] = {0, 0, 0, 0};
  int octet_idx_tmp = 0;      // いま読んでいる数(0-3)
  int cur_num_tmp = 0;        // いま読んでいる数の値
  bool has_digit_tmp = false; // いま読んでいる数に数字があるか
  bool ok_tmp = true;
  for (int i = 0; a_ip_str[i] != '\0' && ok_tmp; i++) {
    const char c = a_ip_str[i];
    if (c >= '0' && c <= '9') {
      cur_num_tmp = cur_num_tmp * 10 + (c - '0');
      has_digit_tmp = true;
      ok_tmp = (cur_num_tmp <= 255); // 0-255
    } else if (c == '.') {
      ok_tmp = has_digit_tmp && octet_idx_tmp < 3;
      if (ok_tmp) {
        octets_tmp[octet_idx_tmp++] = cur_num_tmp;
        cur_num_tmp = 0;
        has_digit_tmp = false;
      }
    } else if (c != ' ' && c != '\t') {
      ok_tmp = false; // 無効な文字
    }
  }
  if (!ok_tmp || !has_digit_tmp || octet_idx_tmp != 3) {
    a_serial.print("ERROR Parsing IP (expected 4 numbers 0-255 like 192.168.1.1): ");
    a_serial.println(a_ip_str);
    return IPAddress(0, 0, 0, 0);
  }
  octets_tmp[3] = cur_num_tmp;
  return IPAddress(octets_tmp[0], octets_tmp[1], octets_tmp[2], octets_tmp[3]);
}

/// @brief Ethernetを初期化する. IPアドレスは keys.h の ETHER_LOCAL_IP など. 送信先(PC)は ETHER_GATEWAY.
/// @param a_cs_pin W5500のCSピン番号.
/// @param a_mac_addr MACアドレス(6バイト).
/// @param a_serial 出力先シリアルの指定.
/// @return 初期化に成功した場合はtrueを, 失敗した場合はfalseを返す.
bool mrd_ether_init(int a_cs_pin, byte *a_mac_addr, HardwareSerial &a_serial) {
  a_serial.printf("Wired LAN MAC Address: %02X:%02X:%02X:%02X:%02X:%02X\n", a_mac_addr[0], a_mac_addr[1],
                  a_mac_addr[2], a_mac_addr[3], a_mac_addr[4], a_mac_addr[5]);
  a_serial.print("Initializing Ethernet... ");

  // IPアドレス文字列をパース
  IPAddress local_ip_tmp = mrd_parse_ip_addr(ETHER_LOCAL_IP, a_serial);
  IPAddress gateway_tmp = mrd_parse_ip_addr(ETHER_GATEWAY, a_serial);
  IPAddress subnet_tmp = mrd_parse_ip_addr(ETHER_SUBNET, a_serial);
  IPAddress dns_tmp = mrd_parse_ip_addr(ETHER_DNS, a_serial);
  if (dns_tmp == IPAddress(0, 0, 0, 0) || !mrd_validate_network_cfg(local_ip_tmp, gateway_tmp, subnet_tmp, a_serial)) {
    a_serial.println("ERROR: Please check your IP address format in keys.h");
    return false;
  }

  // W5500のリセットを配線している場合(PIN_RESET_LAN >= 0)は, 初期化の前にリセットする
  if (PIN_RESET_LAN >= 0) {
    pinMode(PIN_RESET_LAN, OUTPUT);
    digitalWrite(PIN_RESET_LAN, LOW);
    delay(1);
    digitalWrite(PIN_RESET_LAN, HIGH);
    delay(100); // リセット後, W5500が動き出すまで待つ
  }

  // 標準Ethernetライブラリでの初期化
  Ethernet.init(a_cs_pin);
  Ethernet.begin(a_mac_addr, local_ip_tmp, dns_tmp, gateway_tmp, subnet_tmp);
  if (Ethernet.localIP() != local_ip_tmp) {
    a_serial.println("FAILED: IP address mismatch. Check hardware connections and network settings");
    return false;
  }
  a_serial.println("OK");
  a_serial.print("Ether Local IP (Board's IP) => ");
  a_serial.println(Ethernet.localIP());
  a_serial.print("Ether Gateway IP (PC's IP) => ");
  a_serial.println(Ethernet.gatewayIP());
  mrd_ether_send_ip = gateway_tmp;

  // UDP開始
  if (!udp_et.begin(UDP_RECV_PORT)) {
    a_serial.printf("ERROR: Failed to start UDP on port %d\n", UDP_RECV_PORT);
    return false;
  }
  a_serial.printf("UDP receive port: %d\n", UDP_RECV_PORT);
  return true;
}

/// @brief 受信したパケットを1つ読む(待たない). 送信元が ETHER_GATEWAY(PC)でないもの, 長さが足りないものは捨てる.
/// @return a_len バイト以上のパケットを a_buf に読めた場合はtrue. 受信バッファが空ならfalse.
static bool mrd_ether_udp_read_one(byte *a_buf, int a_len) {
  int size_tmp;
  while ((size_tmp = udp_et.parsePacket()) > 0) { // parsePacket() は前のパケットの残りを捨てる
    if (size_tmp >= a_len && udp_et.remoteIP() == mrd_ether_send_ip) {
      udp_et.read(a_buf, a_len);
      return true;
    }
  }
  return false;
}

/// @brief 第一引数のMeridim配列にUDP経由でデータを受信, 格納する(WiFiの mrd_wifi_udp_recv と同じ動き).
///        W5500はSPI経由で読むので, 1msごとに受信を確認する.
///        溜まったフレームは捨てずに, 届いた順に1回に1つずつ読む. 遅れて届いた返信も次のフレームで使うので,
///        連番が飛ばない(ESP SKIP が出ない). 最新だけ使うと, 遅れた返信を捨てるたびに連番が飛ぶ.
/// @param a_meridim_bval バイト型のMeridim配列.
/// @param a_len バイト型のMeridim配列の長さ.
/// @param a_timeout_ms 受信待ちの上限(ms).
/// @return 受信した場合はtrueを, タイムアウトした場合はfalseを返す.
bool mrd_ether_udp_recv(byte *a_meridim_bval, int a_len, unsigned long a_timeout_ms) {
  Meridim90Union kept_tmp; // フレームを丸ごと受信できたときだけ a_meridim_bval に書く
  if (a_len > (int)sizeof(kept_tmp.bval)) {
    return false;
  }
  const unsigned long start_tmp = millis();
  while (!mrd_ether_udp_read_one(kept_tmp.bval, a_len)) {
    if (millis() - start_tmp >= a_timeout_ms) {
      return false;
    }
    delay(1);
  }
  memcpy(a_meridim_bval, kept_tmp.bval, a_len);
  return true;
}

/// @brief 第一引数のMeridim配列のデータをUDP経由で ETHER_GATEWAY(PC), UDP_SEND_PORT に送信する.
/// @param a_meridim_bval バイト型のMeridim配列.
/// @param a_len バイト型のMeridim配列の長さ.
/// @return 送信できた場合はtrueを返す.
bool mrd_ether_udp_send(byte *a_meridim_bval, int a_len) {
  if (udp_et.beginPacket(mrd_ether_send_ip, UDP_SEND_PORT) == 0) {
    return false; // パケット開始に失敗
  }
  if (udp_et.write(a_meridim_bval, a_len) != size_t(a_len)) {
    return false; // 書き込みサイズが異なる
  }
  return udp_et.endPacket() == 1; // 成功時は1を返す
}

#endif // __MERIDIAN_ETHER_H__
