#ifndef __MERIDIAN_WIFI_H__
#define __MERIDIAN_WIFI_H__

// ヘッダファイルの読み込み
#include "config.h"
#include "keys.h"
#include "main.h"
#include "mrd_util.h"

// ライブラリ導入
#include <WiFi.h>
#include <lwip/sockets.h>

// 送受信に使うUDPソケット(UDP_RECV_PORT で受信).
// select() で待つので, 受信したらすぐ起きる. delay(1) の空回りがなく, ウォッチドッグも止まらない.
static int mrd_wifi_udp_fd = -1;
static sockaddr_in mrd_wifi_send_addr = {};

//==================================================================================================
//  WiFi 関連の処理
//==================================================================================================

/// @brief 送信先(WIFI_SEND_IP, UDP_SEND_PORT)を決める. 数字のIPはすぐ決まり, ホスト名は接続中だけ名前解決する.
///        決まらなければ再接続のときにもう一度試す.
/// @param a_connected WiFiに接続しているか.
/// @return 送信先が決まった場合はtrue.
static bool mrd_wifi_resolve_send_ip(bool a_connected) {
  IPAddress send_ip_tmp;
  if (!send_ip_tmp.fromString(WIFI_SEND_IP) && !(a_connected && WiFi.hostByName(WIFI_SEND_IP, send_ip_tmp))) {
    return false;
  }
  mrd_wifi_send_addr.sin_family = AF_INET;
  mrd_wifi_send_addr.sin_port = htons(UDP_SEND_PORT);
  mrd_wifi_send_addr.sin_addr.s_addr = (uint32_t)send_ip_tmp;
  return true;
}

/// @brief WiFiの接続を待つ(50msごとに確認. 0.5秒ごとに "." を表示, 10秒でタイムアウト).
/// @param a_serial 出力先シリアルの指定.
/// @return 接続できればtrue, タイムアウトならfalse.
static bool mrd_wifi_wait_connected(HardwareSerial &a_serial) {
  int i = 0;
  while (WiFi.status() != WL_CONNECTED) { // https://www.arduino.cc/en/Reference/WiFiStatus 戻り値一覧
    i++;
    if (i % 10 == 0) { // 0.5秒ごとに接続状況を出力
      a_serial.print(".");
    }
    delay(50);     // 接続が完了するまでループで待つ
    if (i > 200) { // 10秒でタイムアウト
      a_serial.println("Wifi init TIMEOUT.");
      return false;
    }
  }
  return true;
}

/// @brief UDPの受信ソケット(UDP_RECV_PORT)を開き直す. mrd_wifi_udp_fd に入れる(失敗なら-1).
/// @param a_serial 出力先シリアルの指定.
/// @return 開けばtrue.
static bool mrd_wifi_open_socket(HardwareSerial &a_serial) {
  if (mrd_wifi_udp_fd >= 0) {
    close(mrd_wifi_udp_fd);
  }
  mrd_wifi_udp_fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  if (mrd_wifi_udp_fd < 0) {
    a_serial.println("ERROR: Cannot create the UDP socket.");
    return false;
  }
  sockaddr_in recv_addr_tmp = {};
  recv_addr_tmp.sin_family = AF_INET;
  recv_addr_tmp.sin_port = htons(UDP_RECV_PORT);
  recv_addr_tmp.sin_addr.s_addr = htonl(INADDR_ANY);
  if (bind(mrd_wifi_udp_fd, (sockaddr *)&recv_addr_tmp, sizeof(recv_addr_tmp)) < 0) {
    a_serial.println("ERROR: Cannot bind UDP_RECV_PORT.");
    close(mrd_wifi_udp_fd);
    mrd_wifi_udp_fd = -1;
    return false;
  }
  return true;
}

/// @brief WiFiを初期化する.
///        固定IPの設定(WiFi.config())に失敗したら, メッセージを出して止める.
///        接続できなくても, 送信先の解決とUDPソケットの準備は行う. ソケットは再接続後も使えるので,
///        loop() の mrd_wifi_keep_connected() が再接続すれば通信が始まる.
/// @param a_ssid WiFiアクセスポイントのSSID.
/// @param a_pass WiFiアクセスポイントのパスワード.
/// @param a_fixed_ip 固定IPを使うか. trueなら a_ip, a_gateway, a_subnet を WiFi.config() で設定する.
/// @param a_ip 固定IPの場合のESP32のIPアドレス.
/// @param a_gateway 固定IPの場合のゲートウェイ.
/// @param a_subnet 固定IPの場合のサブネットマスク.
/// @param a_serial 出力先シリアルの指定.
/// @return 接続とUDPソケットの準備に成功した場合はtrueを, 失敗した場合はfalseを返す.
bool mrd_wifi_init(const char *a_ssid, const char *a_pass, bool a_fixed_ip, IPAddress a_ip, IPAddress a_gateway,
                   IPAddress a_subnet, HardwareSerial &a_serial) {
  WiFi.disconnect(true, true); // 新しい接続のためにWiFi接続をリセット
  delay(100);
  // 固定IPは disconnect() の後, begin() の前に設定する(disconnect() で設定が消えるため).
  // 失敗は設定の誤りで, 再接続しても直らないので止める(エラーLEDを点滅).
  if (a_fixed_ip && !WiFi.config(a_ip, a_gateway, a_subnet)) {
    mrd_err_stop(mrd_pin_err_led(), "ERROR: WiFi.config() failed. Check FIXED_IP_ADDR, FIXED_IP_GATEWAY, FIXED_IP_SUBNET in 'keys.h'.",
                 a_serial);
  }
  WiFi.begin(a_ssid, a_pass); // WiFiに接続
  // タイムアウトしても下でソケットは準備する. 再接続は loop() で続ける.
  const bool connected_tmp = mrd_wifi_wait_connected(a_serial);

  // モデムスリープ(STAモードの既定)は受信を最大でビーコン間隔1回分遅らせるので切る.
  // WIIMOTE(Bluetooth, setup()で開始)と併用するときはESP-IDFの共存機能にモデムスリープが必要なので残す.
  if (MOUNT_PAD != WIIMOTE) {
    WiFi.setSleep(false);
  }

  // 先にUDPソケットを開く. WIFI_SEND_IP がまだ解決できなくても必要(再接続時にもう一度解決する).
  if (!mrd_wifi_open_socket(a_serial)) {
    return false;
  }
  if (!mrd_wifi_resolve_send_ip(connected_tmp)) {
    a_serial.println("ERROR: Cannot resolve WIFI_SEND_IP. Check 'keys.h'.");
    return false;
  }
  return connected_tmp;
}

/// @brief WiFiの接続を保つ. 毎フレーム呼ぶ. 切れていれば5秒に1回 WiFi.reconnect() を呼ぶ(待たずに戻る).
///        UDPソケットはそのまま使える. 切断と再接続をシリアルに1行ずつ表示する.
///        接続中に UDPソケットが開いていなければ5秒に1回開き直し, 送信先のホスト名が決まっていなければ30秒に1回解決する.
/// @param a_serial 出力先シリアルの指定.
/// @return 接続中ならtrue, 切れていればfalseを返す.
bool mrd_wifi_keep_connected(HardwareSerial &a_serial) {
  const unsigned long retry_ms_tmp = 5000;    // 切断中に WiFi.reconnect() を呼ぶ間隔
  static bool was_connected_tmp = true;       // 初期化に失敗したときの表示は setup() が行う
  const unsigned long resolve_ms_tmp = 30000; // 名前解決をやり直す間隔(DNSが応答しないと数秒止まることがあるので長め)
  static unsigned long last_try_ms_tmp = 0;
  static unsigned long last_socket_ms_tmp = 0;
  static unsigned long last_resolve_ms_tmp = 0;
  static bool resolve_err_shown_tmp = false;
  const unsigned long now_ms_tmp = millis();
  if (WiFi.status() == WL_CONNECTED) {
    bool retry_now_tmp = false;
    if (!was_connected_tmp) {
      a_serial.print("WiFi connected. ESP32's IP address => ");
      a_serial.println(WiFi.localIP());
      was_connected_tmp = true;
      retry_now_tmp = true; // つながったらすぐ試す
    }
    // 初期化でソケットを開けなかったとき
    if (mrd_wifi_udp_fd < 0 && (retry_now_tmp || now_ms_tmp - last_socket_ms_tmp >= retry_ms_tmp)) {
      last_socket_ms_tmp = now_ms_tmp;
      mrd_wifi_open_socket(a_serial);
    }
    // WIFI_SEND_IP のホスト名がまだ解決できていなければ解決する(初期化の後でつながったときも含む).
    // エラーの表示は接続ごとに1回.
    if (mrd_wifi_send_addr.sin_family != AF_INET && (retry_now_tmp || now_ms_tmp - last_resolve_ms_tmp >= resolve_ms_tmp)) {
      last_resolve_ms_tmp = now_ms_tmp;
      if (retry_now_tmp) {
        resolve_err_shown_tmp = false;
      }
      if (!mrd_wifi_resolve_send_ip(true) && !resolve_err_shown_tmp) {
        a_serial.println("ERROR: Cannot resolve WIFI_SEND_IP. Check 'keys.h'.");
        resolve_err_shown_tmp = true;
      }
    }
    return true;
  }
  if (was_connected_tmp) {
    a_serial.println("WiFi disconnected. Reconnecting...");
    was_connected_tmp = false;
    last_try_ms_tmp = now_ms_tmp; // WiFiドライバも自分で再接続するので, 最初の1回分は待つ
  }
  if (now_ms_tmp - last_try_ms_tmp >= retry_ms_tmp) {
    last_try_ms_tmp = now_ms_tmp;
    WiFi.reconnect(); // 待たずに戻る. 接続を試し始めるだけ
  }
  return false;
}

/// @brief 受信したデータグラムを1つ読む(待たない). 送信元が WIFI_SEND_IP でないもの, 長さが足りないものは捨てる.
/// @return a_len バイト以上のデータグラムを a_buf に読めた場合はtrue. 受信バッファが空ならfalse.
static bool mrd_wifi_udp_read_one(byte *a_buf, int a_len) {
  while (true) {
    sockaddr_in from_tmp = {};
    socklen_t from_len_tmp = sizeof(from_tmp);
    const int n = recvfrom(mrd_wifi_udp_fd, a_buf, a_len, MSG_DONTWAIT, (sockaddr *)&from_tmp, &from_len_tmp);
    if (n < 0) {
      return false; // 受信なし(またはソケットエラー)
    }
    // WIFI_SEND_IP のPCからのものだけ使う. 短いパケットは捨て, 長いものは a_len で切る.
    if (from_tmp.sin_addr.s_addr == mrd_wifi_send_addr.sin_addr.s_addr && n >= a_len) {
      return true;
    }
  }
}

/// @brief 第一引数のMeridim配列にUDP経由でデータを受信, 格納する.
///        パケットが届くまで select() でタスクを休ませ, 届いたらすぐ戻る.
///        溜まったフレームは捨てずに, 届いた順に1回に1つずつ読む. 遅れて届いた返信も次のフレームで使うので,
///        連番が飛ばない(ESP SKIP が出ない). 最新だけ使うと, 遅れた返信を捨てるたびに連番が飛ぶ.
/// @param a_meridim_bval バイト型のMeridim配列.
/// @param a_len バイト型のMeridim配列の長さ.
/// @param a_timeout_ms 受信待ちの上限(ms). 0なら受信バッファを1回確認するだけ.
/// @return 受信した場合はtrueを, タイムアウトした場合はfalseを返す.
bool mrd_wifi_udp_recv(byte *a_meridim_bval, int a_len, unsigned long a_timeout_ms) {
  Meridim90Union kept_tmp; // フレームを丸ごと受信できたときだけ a_meridim_bval に書く
  if (mrd_wifi_udp_fd < 0 || a_len > (int)sizeof(kept_tmp.bval)) {
    return false;
  }
  const unsigned long start_tmp = millis();
  while (!mrd_wifi_udp_read_one(kept_tmp.bval, a_len)) {
    const unsigned long elapsed_tmp = millis() - start_tmp;
    if (elapsed_tmp >= a_timeout_ms) {
      return false;
    }
    fd_set read_fds_tmp;
    FD_ZERO(&read_fds_tmp);
    FD_SET(mrd_wifi_udp_fd, &read_fds_tmp);
    timeval tv = {0, (long)((a_timeout_ms - elapsed_tmp) * 1000)};
    if (select(mrd_wifi_udp_fd + 1, &read_fds_tmp, nullptr, nullptr, &tv) <= 0) {
      return false; // タイムアウト(またはソケットエラー)
    }
  }
  memcpy(a_meridim_bval, kept_tmp.bval, a_len);
  return true;
}

/// @brief 第一引数のMeridim配列のデータをUDP経由でWIFI_SEND_IP, UDP_SEND_PORTに送信する.
/// @param a_meridim_bval バイト型のMeridim配列.
/// @param a_len バイト型のMeridim配列の長さ.
/// @return 送信したらtrueを返す. ソケットか送信先がまだなければfalse.
bool mrd_wifi_udp_send(byte *a_meridim_bval, int a_len) {
  if (mrd_wifi_udp_fd < 0 || mrd_wifi_send_addr.sin_family != AF_INET) { // ソケットか送信先がまだない
    return false;
  }
  // WiFiが混んでいて ENOMEM などで失敗しても, このフレームを落とすだけ
  sendto(mrd_wifi_udp_fd, a_meridim_bval, a_len, 0, (sockaddr *)&mrd_wifi_send_addr,
         sizeof(mrd_wifi_send_addr));
  return true;
}

#endif // __MERIDIAN_WIFI_H__
