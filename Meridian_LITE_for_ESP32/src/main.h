#ifndef __MERIDIAN_MAIN_FUNC__
#define __MERIDIAN_MAIN_FUNC__

// ヘッダファイルの読み込み
#include "config.h"

#ifndef MONITOR_UDP_TIMEOUT
#define MONITOR_UDP_TIMEOUT 1 // config.h にないときは表示する
#endif

// ライブラリ導入
#include <Adafruit_BNO055.h>            // 9軸センサBNO055用
#include <MPU6050_6Axis_MotionApps20.h> // MPU6050用
#include <Meridian.h>                   // Meridianのライブラリ導入
extern MERIDIANFLOW::Meridian mrd;
class MrdHalfDuplexUart;         // 半二重UART (mrd_module/sv_base.h で定義)
class IcsHalfDuplexClass;        // ICSサーボ (mrd_module/sv_ics.h で定義)
class FeetechHalfDuplexClass;    // FEETECHサーボ (mrd_module/sv_ftc.h で定義)
class Dynamixel2HalfDuplexClass; // DYNAMIXEL 2.0サーボ (mrd_module/sv_dxl2.h で定義)
class FutabaHalfDuplexClass;     // FUTABA RS30xサーボ (mrd_module/sv_ftbrx.h で定義)
class XbusHalfDuplexClass;       // JR XBUSサーボ (mrd_module/sv_xbus.h で定義)
class HitecHalfDuplexClass;      // Hitec HSRサーボ (mrd_module/sv_hitec.h で定義)
class PmxHalfDuplexClass;        // KONDO PMXサーボ (mrd_module/sv_pmx.h で定義)
class Dynamixel1HalfDuplexClass; // DYNAMIXEL 1.0サーボ (mrd_module/sv_dxl1.h で定義)
extern MrdHalfDuplexUart sv_uart_l;
extern MrdHalfDuplexUart sv_uart_r;
extern IcsHalfDuplexClass ics_l;
extern IcsHalfDuplexClass ics_r;
extern FeetechHalfDuplexClass ftc_l;
extern FeetechHalfDuplexClass ftc_r;
extern Dynamixel2HalfDuplexClass dxl2_l;
extern Dynamixel2HalfDuplexClass dxl2_r;
extern FutabaHalfDuplexClass ftb_l;
extern FutabaHalfDuplexClass ftb_r;
extern XbusHalfDuplexClass xbus_l;
extern XbusHalfDuplexClass xbus_r;
extern HitecHalfDuplexClass htc_l;
extern HitecHalfDuplexClass htc_r;
extern PmxHalfDuplexClass pmx_l;
extern PmxHalfDuplexClass pmx_r;
extern Dynamixel1HalfDuplexClass dxl1_l;
extern Dynamixel1HalfDuplexClass dxl1_r;

/// @brief ピンを LED 以外に使うか. PWM_PIN_MODE 1 は本体PWM, 2 は PCA9685 用のI2C1 にピンを使う.
inline bool mrd_pin_used_for_other(int a_pin) {
  if (PWM_PIN_MODE == 1 && (a_pin == PIN_PWM_0 || a_pin == PIN_PWM_1)) {
    return true;
  }
  return PWM_PIN_MODE == 2 && (a_pin == PIN_I2C1_SDA || a_pin == PIN_I2C1_SCL);
}

/// @brief エラーLEDのピン(PIN_ERR_LED). そのピンを LED 以外に使うときは LED なし(-1).
inline int mrd_pin_err_led() { return (PIN_ERR_LED >= 0 && !mrd_pin_used_for_other(PIN_ERR_LED)) ? PIN_ERR_LED : -1; }

/// @brief Bluetooth接続確認用LEDのピン(PIN_LED_BT). そのピンを LED 以外に使うときは LED なし(-1).
inline int mrd_pin_led_bt() { return (PIN_LED_BT >= 0 && !mrd_pin_used_for_other(PIN_LED_BT)) ? PIN_LED_BT : -1; }

/// @brief LEDを点灯/消灯する. ピン番号が負(ピンをPWM等に使うためLEDなし)なら何もしない.
inline void mrd_led_write(int a_pin, int a_val) {
  if (a_pin >= 0) {
    digitalWrite(a_pin, a_val);
  }
}

//------------------------------------------------------------------------------------
//  列挙型
//------------------------------------------------------------------------------------

enum UartLine { // サーボ系統の列挙型(L,R,C)
  L,            // L系統(左)
  R,            // R系統(右)
  C             // C系統(中央)
};

enum ServoType { // サーボプロトコルのタイプ
  NOSERVO = 0,   // サーボなし
  PWM_S = 1,     // 本体ピンのPWM(スロット単位で使用. sv_pwm.h)
  PCA9685 = 11,  // I2CのPCA9685でPWM出力(スロット単位で使用. sv_pwm.h)
  FTBRSX = 21,   // FUTABA_RSxTTL (RS30x)
  DXL1 = 31,     // DYNAMIXEL 1.0 (AX/RX/EX/MX)
  DXL2 = 32,     // DYNAMIXEL 2.0 (Xシリーズ)
  KOICS3 = 43,   // KONDO_ICS 3.5 / 3.6
  KOPMX = 44,    // KONDO_PMX (RS-485)
  JRXBUS = 51,   // JRPROPO_XBUS
  FTCSTS = 61,   // FEETECH_STS
  FTCSCS = 62,   // FEETECH_SCS
  HTCHSR = 71    // Hitec_HSR (HMIシリアル)
};

/// @brief UARTを使わないスロット用のサーボタイプか(1:本体PWM, 11:PCA9685).
///        このスロットはUARTの系統では扱わず, sv_pwm.h のPWM出力が指令値を使う.
inline bool mrd_servo_is_pwm_type(int a_type) { return a_type == PWM_S || a_type == PCA9685; }

/// @brief サーボコマンドの下位8bit(コマンドの番号)を取り出す. 上位のbit13〜15はフラグなので除く.
///        0/2:脱力, 1:位置指定, 3以上:パラメータ系コマンド.
inline uint8_t mrd_servo_cmd_low8_get(short a_cmd) { return uint8_t(a_cmd & 0xFF); }

/// @brief サーボコマンドがトルクON(位置指定, 下位8bitが1)か.
inline bool mrd_servo_cmd_is_on(short a_cmd) { return mrd_servo_cmd_low8_get(a_cmd) == 1; }

enum ImuAhrsType { // 6軸9軸センサ種の列挙型(NO_IMU, MPU6050_IMU, MPU9250_IMU, BNO055_AHRS, LSM6DSV16X_IMU)
  NO_IMU = 0,        // IMU/AHRS なし.
  MPU6050_IMU = 1,   // MPU6050
  MPU9250_IMU = 2,   // MPU9250
  BNO055_AHRS = 3,   // BNO055
  LSM6DSV16X_IMU = 4 // LSM6DSV16X (秋月電子 AE-LSM6DSV16X など)
};
/// @brief MPU6050/MPU9250(DMPで姿勢を読む)か.
constexpr bool mrd_imu_is_mpu(int a_type) { return a_type == MPU6050_IMU || a_type == MPU9250_IMU; }
/// @brief このファームで読めるIMU/AHRSか(NO_IMU と範囲外の値は false).
constexpr bool mrd_imu_known(int a_type) {
  return mrd_imu_is_mpu(a_type) || a_type == BNO055_AHRS || a_type == LSM6DSV16X_IMU;
}

enum PadType {   // リモコン種の列挙型(NONE, PC, MERIMOTE, BLUERETRO, SBDBT, KRR5FH)
  NONE = 0,      // リモコンなし
  PC = 0,        // PCから届いたリモコン値を使用
  MERIMOTE = 1,  // MERIMOTE(未導入)
  BLUERETRO = 2, // BLUERETRO(未導入)
  SBDBT = 3,     // SBDBT(未導入)
  KRR5FH = 4,    // KRR5FH
  WIIMOTE = 5,   // WIIMOTE / WIIMOTE + Nunchuk
  WIIMOTE_C = 6, // WIIMOTE+Classic
};

enum PadButton {  // リモコンボタンの列挙型
  PAD_SELECT = 1, // Select
  PAD_HOME = 2,   // HOME
  PAD_L3 = 2,     // L3
  PAD_R3 = 4,     // R3
  PAD_START = 8,  // Start
  PAD_UP = 16,    // 十字上
  PAD_RIGHT = 32, // 十字右
  PAD_DOWN = 64,  // 十字下
  PAD_LEFT = 128, // 十字左
  PAD_L2 = 256,   // L2
  PAD_R2 = 512,   // R2
  PAD_L1 = 1024,  // L1
  PAD_R1 = 2048,  // R1
  PAD_bU = 4096,  // △ 上
  PAD_bR = 8192,  // o 右
  PAD_bD = 16384, // x 下
  PAD_bL = 32768  // ◻︎ 左
};

enum BinHexDec { // 数値表示タイプの列挙型(Bin, Hex, Dec)
  Bin = 0,       // BIN
  Hex = 1,       // HEX
  Dec = 2,       // DEC
};

//------------------------------------------------------------------------------------
//  変数
//------------------------------------------------------------------------------------

// システム用の変数
const int MRDM_BYTE = MRDM_LEN * 2;    // Meridim配列のバイト型の長さ
const int MRD_ERR = MRDM_LEN - 2;      // エラーフラグの格納場所(配列の末尾から2つめ)
const int MRD_ERR_u = MRD_ERR * 2 + 1; // エラーフラグの格納場所(上位8ビット)
const int MRD_ERR_l = MRD_ERR * 2;     // エラーフラグの格納場所(下位8ビット)
const int MRD_CKSM = MRDM_LEN - 1;     // チェックサムの格納場所(配列の末尾)
const int PAD_LEN = 5;                 // リモコン用配列の長さ
const uint16_t MRD_SERVO_RISE_MS = 1000; // トルクオン時のゆっくり立ち上げの既定の時間(ms). mrd_servo_set_rise_ms() で変えられる
const unsigned long MRD_SERVO_READ_WAIT_FRAMES = 50; // 起動後, 実角度を読めないサーボを脱力で送り続ける上限(フレーム)
const float MRD_GYRO_LIMIT_DEG = 10.0f;   // ジャイロ補正の既定の上限(±degree). mrd_gyro_set_limit() で変えられる
const float MRD_GYRO_DEADBAND_DPS = 2.0f; // ジャイロ補正の既定の不感帯(±deg/s). mrd_gyro_set_limit() で変えられる
TaskHandle_t thp[4];                   // マルチスレッドのタスクハンドル格納用

//------------------------------------------------------------------------------------
//  クラス・構造体・共用体
//------------------------------------------------------------------------------------

// Meridim配列用の共用体の設定
typedef union {
  short sval[MRDM_LEN + 4];           // short型で90個の配列データを持つ
  unsigned short usval[MRDM_LEN + 2]; // 上記のunsigned short型
  uint8_t bval[MRDM_BYTE + 4];        // byte型で180個の配列データを持つ
  uint8_t ubval[MRDM_BYTE + 4];       // 上記のunsigned byte型
} Meridim90Union;
Meridim90Union s_udp_meridim;      // Meridim配列データ送信用(short型, センサや角度は100倍値)
Meridim90Union r_udp_meridim;      // Meridim配列データ受信用
Meridim90Union r_udp_meridim_last; // 最後に受け付けた受信データ(タイムアウト・不正・重複のフレームの代わりに使う)

// フラグ用変数
struct MrdFlags {
  bool m_cnt_frame_reset = false;         // フレーム管理時計をリセットする
  bool m_board_restart = false;           // 返信を送った後でボードを再起動する(MCMD_BOARD_RESTART)
  bool m_udp_failsafe = false;            // 正しいフレームが届かず全サーボを脱力中(UDP_FAILSAFE_MS)
  bool m_frame_delay = false;             // このフレームの処理が時間内に終わらなかった(ERRBIT_11_BOARD_DELAY)
  bool m_wifi_down = false;               // WiFiが切れている(エラーLEDを点灯)
  bool m_imu_stale = false;               // IMU/AHRSの値が更新されていない(ジャイロ補正を止め, エラーLEDを点灯. mrd_gyro.h)
  bool m_eeprom_protect = EEPROM_PROTECT; // EEPROMの書き込みプロテクト.
  bool m_udp_rcvd = false;                // UDPのデータ受信判定

  bool m_udp_recv_mode = MODE_UDP_RECEIVE; // PCからのデータ受信実施(0:OFF, 1:ON, 通常は1)
  bool m_udp_send_mode = MODE_UDP_SEND;    // PCへのデータ送信実施(0:OFF, 1:ON, 通常は1)
  bool m_meridim_rcvd = false;             // Meridimが正しく受信できたか.
};
MrdFlags flg;

// シーケンス番号管理用の変数
struct MrdSq {
  int m_s_inc = 0;         // フレーム毎に0-59999をカウントし, 送信
  int m_r_last = 0;        // 最後に受け付けたフレームのシーケンス番号(次の予想値はこの+1)
  bool m_r_synced = false; // m_r_last が有効か(起動後に1度でもフレームを受け付けたか)
};
MrdSq mrdsq;

// タイマー管理用の変数
struct MrdTimer {
  int m_cnt_loop = 0;               // サイン計算用の循環カウンタ
  int m_cnt_loop_dlt = 2;           // サイン計算用の循環カウンタを1フレームにいくつ進めるか
  int m_cnt_loop_max = 359999;      // 循環カウンタの最大値
  unsigned long m_udp_valid_ms = 0; // 最後に正しいフレームを受け付けた時刻(ms. UDP_FAILSAFE_MS用)
};
MrdTimer tmr;

// エラーカウント用(ボードで数えられるものだけ. PC側の受信エラーはPCが数える)
struct MrdErr {
  int m_pc_esp = 0;   // ESP32の受信エラー(PCからのUDP. タイムアウトとチェックサムの不一致)
  int m_esp_skip = 0; // PCからESP32へのUDP受信で連番が飛んだ回数
};
MrdErr err;

typedef union // リモコン値格納用
{
  short sval[PAD_LEN];        // short型で PAD_LEN 個の配列データを持つ
  uint16_t usval[PAD_LEN];    // 上記のunsigned short型
  int8_t bval[PAD_LEN * 2];   // 上記のbyte型
  uint8_t ubval[PAD_LEN * 2]; // 上記のunsigned byte型
  uint64_t ui64val;           // [0]-[3]の64bit(mrd_pad_read の値)
                              // [0]button, [1]pad.stick_L_x:pad.stick_L_y,
                              // [2]pad.stick_R_x:pad.stick_R_y, [3]pad.L2_val:pad.R2_val
} PadUnion;
PadUnion pad_array = {0}; // pad値の格納用配列

// 6軸or9軸センサーの値
struct AhrsValue {
  Adafruit_BNO055 m_bno = Adafruit_BNO055(55, 0x28, &Wire); // BNO055のインスタンス

  MPU6050 m_mpu6050;        // MPU6050のインスタンス
  uint8_t m_dev_status;     // デバイス操作の結果(0:成功, 0以外:エラー)
  uint16_t m_pkt_size;      // DMPパケットのサイズ(既定は42バイト)
  uint8_t m_fifo_buf[64];   // FIFOの読み出しバッファ
  Quaternion m_q;           // [w, x, y, z]         クォータニオン
  VectorFloat m_gravity;    // [x, y, z]            重力ベクトル
  float m_ypr[3];           // [yaw, pitch, roll]   ヨー・ピッチ・ロール
  float m_yaw_origin = 0;   // ヨー軸の補正センター値
  float m_yaw_source = 0;   // ヨー軸のソースデータ保持用
  float m_roll_origin = 0;  // ロール軸の補正センター値(MCMD_SENSOR_ALL_CALIB)
  float m_roll_source = 0;  // ロール軸のソースデータ保持用
  float m_pitch_origin = 0; // ピッチ軸の補正センター値(MCMD_SENSOR_ALL_CALIB)
  float m_pitch_source = 0; // ピッチ軸のソースデータ保持用

  float m_read[16]; // IMUから読んだ一次データ(acc_x,y,z, gyro_x,y,z, mag_x,y,z, gr_x,y,z, rpy_r,p,y, temp)

  float m_result[16];                    // 加工後の最新のIMUデータ(二次データ)
  VectorInt16 m_aa;                      // [x, y, z]            加速度センサの測定値
  VectorInt16 m_gyro;                    // [x, y, z]            角速度センサの測定値
  float m_mag_scale[3] = {0.15f, 0.15f, 0.15f}; // MPU9250(AK8963)の磁気センサ感度(uT/LSB, 感度補正込み)
  bool m_mag_available = false;                 // MPU9250(AK8963)の磁気センサを検出したか
  uint32_t m_result_cnt = 0;                    // m_result を更新した回数(ahrs_mux で保護. 値が止まっていないかの確認用)
};
AhrsValue ahrs;
// ahrs.m_read はCore0のセンサのタスクの作業用, ahrs.m_result は読み終えた最新の1組.
// m_read から m_result への移し替え, loop() の取り出し, 姿勢の原点(m_*_origin)の読み書きはこのロックの中で行う
// (値が混ざらないように).
portMUX_TYPE ahrs_mux = portMUX_INITIALIZER_UNLOCKED;

// INA226(電流・電圧センサ)の値. Core0のセンサのタスクが書き, loop()が読む(ahrs_mux で保護. mrd_wire0.h)
struct MrdIna226 {
  bool m_mounted = false; // 起動時に見つかったか
  float m_volt = 0;       // バスの電圧(V)
  float m_milliamp = 0;   // 電流(mA. シャント抵抗の電圧 / INA226_SHUNT_MOHM)
  unsigned long m_last_ms = 0; // 前回読んだ時刻(ms. Core0のタスクだけが使う)
};
MrdIna226 ina226;

// サーボ用変数. 各配列は IXL_MAX / IXR_MAX の長さで, Meridim の1系統のスロット数(MRD_SERVO_SLOTS)と同じであること
static_assert(IXL_MAX == MRD_SERVO_SLOTS && IXR_MAX == MRD_SERVO_SLOTS, "IXL_MAX and IXR_MAX must equal MRD_SERVO_SLOTS");
struct ServoParam {
  // サーボ送受信のループ処理数(使っているスロットの最大番号+1)
  int m_num_max;

  // 各サーボのマウントありなし(config.hで設定)
  int m_ixl_mount[IXL_MAX]; // L系統
  int m_ixr_mount[IXR_MAX]; // R系統

  // 各サーボのコード上のインデックスに対し, 実際に呼び出すハードウェアのID番号(config.hで設定)
  int m_ixl_id[IXL_MAX]; // L系統の実サーボ呼び出しID番号
  int m_ixr_id[IXR_MAX]; // R系統の実サーボ呼び出しID番号

  // 各サーボの正逆方向補正用配列(config.hで設定)
  int m_ixl_cw[IXL_MAX]; // L系統
  int m_ixr_cw[IXR_MAX]; // R系統

  // 各サーボの直立ポーズトリム値(config.hで設定)
  float m_ixl_trim[IXL_MAX]; // L系統
  float m_ixr_trim[IXR_MAX]; // R系統

  // 各サーボの種類(IXL_MT/IXR_MT の番号. config.hで設定)
  int m_ixl_type[IXL_MAX]; // L系統
  int m_ixr_type[IXR_MAX]; // R系統

  // 各サーボのポジション値(degree)
  float m_ixl_tgt[IXL_MAX] = {0};      // L系統の目標値
  float m_ixr_tgt[IXR_MAX] = {0};      // R系統の目標値
  float m_ixl_tgt_past[IXL_MAX] = {0}; // L系統の前回の値
  float m_ixr_tgt_past[IXR_MAX] = {0}; // R系統の前回の値
  float m_ixl_cmd_past[IXL_MAX] = {0}; // L系統の前回の指令値(移動量制限の基準)
  float m_ixr_cmd_past[IXR_MAX] = {0}; // R系統の前回の指令値(移動量制限の基準)
  bool m_ixl_base_ok[IXL_MAX] = {0};    // L系統の動き出しの基準があるか(起動直後は実角度を読むまで脱力で送る. main.cpp [7-2])
  bool m_ixr_base_ok[IXR_MAX] = {0};    // R系統の動き出しの基準があるか
  bool m_ixl_angle_read[IXL_MAX] = {0}; // L系統の実角度を一度でも読めたか(mrd_servo_read_apply)
  bool m_ixr_angle_read[IXR_MAX] = {0}; // R系統の実角度を一度でも読めたか

  // トルクオン時のゆっくり立ち上げ(main.cpp [7-2]). 脱力からトルクオンにしたら, その時の実角度から
  // 受信した目標値まで m_ix?_rise_ms かけてなめらかに動く. 時間は mrd_servo_set_rise_ms() で変えられる
  bool m_ixl_on_past[IXL_MAX] = {0};            // L系統の前回のフレームでトルクオンだったか
  bool m_ixr_on_past[IXR_MAX] = {0};            // R系統の前回のフレームでトルクオンだったか
  unsigned long m_ixl_rise_t0[IXL_MAX] = {0};   // L系統のトルクオンにした時刻(ms)
  unsigned long m_ixr_rise_t0[IXR_MAX] = {0};   // R系統のトルクオンにした時刻(ms)
  float m_ixl_rise_from[IXL_MAX] = {0};         // L系統の立ち上げの開始角度(degree)
  float m_ixr_rise_from[IXR_MAX] = {0};         // R系統の立ち上げの開始角度(degree)
  uint16_t m_ixl_rise_ms[IXL_MAX] = {0};        // L系統の立ち上げの時間(ms. 0ならなし. setup()で既定値にする)
  uint16_t m_ixr_rise_ms[IXR_MAX] = {0};        // R系統の立ち上げの時間(ms)

  // ジャイロ補正(mrd_gyro.h). トルクオンのスロットの目標値に ゲイン × 角速度 を足す(不感帯と上限あり).
  // 起動時は mrd_gyro_init() で軸0(無効), ゲイン0, 上限 MRD_GYRO_LIMIT_DEG, 不感帯 MRD_GYRO_DEADBAND_DPS.
  // 起動シーケンスから mrd_gyro_set() / mrd_gyro_set_limit() で設定する(EEPROMには保存しない)
  uint8_t m_ixl_gyro_axis[IXL_MAX] = {0};   // L系統の使うジャイロの軸(MrdGyroAxis. 0:無効, 1:x, 2:y, 3:z)
  uint8_t m_ixr_gyro_axis[IXR_MAX] = {0};   // R系統の使うジャイロの軸
  float m_ixl_gyro_gain[IXL_MAX] = {0};     // L系統のゲイン(degree / (deg/s). 符号で向きが決まる)
  float m_ixr_gyro_gain[IXR_MAX] = {0};     // R系統のゲイン
  float m_ixl_gyro_limit[IXL_MAX] = {0};    // L系統の補正の上限(±degree)
  float m_ixr_gyro_limit[IXR_MAX] = {0};    // R系統の補正の上限(±degree)
  float m_ixl_gyro_deadband[IXL_MAX] = {0}; // L系統の不感帯(±deg/s)
  float m_ixr_gyro_deadband[IXR_MAX] = {0}; // R系統の不感帯(±deg/s)

  // サーボのエラーカウンタ配列
  int m_ixl_err[IXL_MAX] = {0}; // L系統
  int m_ixr_err[IXR_MAX] = {0}; // R系統

  // サーボのコンディションステータス配列
  uint16_t m_ixl_stat[IXL_MAX] = {0}; // L系統サーボのコンディションステータス配列
  uint16_t m_ixr_stat[IXR_MAX] = {0}; // R系統サーボのコンディションステータス配列
};
ServoParam sv;

/// @brief 1系統(L か R)のスロットの配列への参照. ServoParam の m_ixl_* / m_ixr_* を系統で選ぶ.
///        目標値, 立ち上げ, ジャイロ補正, トリムの処理で, 系統ごとの三項演算子を並べないために使う.
///        サーボ通信の層では sv_base.h の MrdServoLineRef を使う.
///        m_orig はMeridim配列での系統の先頭, m_line_type は MOUNT_SERVO_TYPE_L/R, m_mt は IXL_MT/IXR_MT.
///        ほかは同じ名前の m_ix?_* 配列.
struct MrdSvLine {
  int m_orig, m_line_type;
  const int *m_mt;
  int *m_mount, *m_cw;
  float *m_trim, *m_tgt, *m_tgt_past, *m_cmd_past;
  bool *m_base_ok, *m_angle_read, *m_on_past;
  unsigned long *m_rise_t0;
  float *m_rise_from;
  uint16_t *m_rise_ms;
  uint8_t *m_gyro_axis;
  float *m_gyro_gain, *m_gyro_limit, *m_gyro_deadband;
  int *m_id;
  int *m_type;
};

// 1系統(p は l か r)の m_ix<p>_* 配列から MrdSvLine を作る(並びは MrdSvLine のメンバの順)
#define MRD_SV_LINE_OF(a_sv, p, ORIG, TYPE, MT)                                                                      \
  MrdSvLine {                                                                                                        \
    ORIG, TYPE, MT, a_sv.m_ix##p##_mount, a_sv.m_ix##p##_cw, a_sv.m_ix##p##_trim, a_sv.m_ix##p##_tgt,                \
        a_sv.m_ix##p##_tgt_past, a_sv.m_ix##p##_cmd_past, a_sv.m_ix##p##_base_ok, a_sv.m_ix##p##_angle_read,         \
        a_sv.m_ix##p##_on_past, a_sv.m_ix##p##_rise_t0, a_sv.m_ix##p##_rise_from, a_sv.m_ix##p##_rise_ms,            \
        a_sv.m_ix##p##_gyro_axis, a_sv.m_ix##p##_gyro_gain, a_sv.m_ix##p##_gyro_limit, a_sv.m_ix##p##_gyro_deadband, \
        a_sv.m_ix##p##_id, a_sv.m_ix##p##_type                                                                       \
  }

/// @brief 系統のスロットの配列への参照を作る. L 以外は R の配列(呼び出し側で L か R かを確かめること).
MrdSvLine mrd_sv_line(ServoParam &a_sv, UartLine a_line) {
  return (a_line == L) ? MRD_SV_LINE_OF(a_sv, l, MRD_L_ORIGIDX, MOUNT_SERVO_TYPE_L, IXL_MT)
                       : MRD_SV_LINE_OF(a_sv, r, MRD_R_ORIGIDX, MOUNT_SERVO_TYPE_R, IXR_MT);
}

// モニタリング設定
struct MrdMonitor {
  bool m_flow = MONITOR_FLOW;           // フローを表示
  bool m_servo_err = MONITOR_ERR_SERVO; // エラーの出たサーボが変わったら表示
  bool m_seq_num = MONITOR_SEQ;         // シーケンス番号チェックを表示
  bool m_pad = MONITOR_PAD;             // リモコンのデータを表示
};
MrdMonitor monitor;

//==================================================================================================
//  関数各種
//==================================================================================================

/// @brief 前回のシーケンス番号から, 次に届く番号の予想値を作る.
/// @param a_prv_num 前回のシーケンス番号.
/// @return 予想したシーケンス番号(0-59999).
uint16_t mrd_seq_predict_num(uint16_t a_prv_num) {
  uint16_t x_tmp = a_prv_num + 1;
  if (x_tmp > 59999) // 0に戻す
  {
    x_tmp = 0;
  }
  return x_tmp;
}

/// @brief シーケンス番号が, 最後に受け付けた番号から何フレーム前か(0なら同じ番号). 番号は0-59999で一周する.
///        例: 最後が5で受け取ったのが3なら2, 最後が0で受け取ったのが59999なら1.
inline int mrd_seq_frames_behind(int a_rcvd, int a_last) { return (a_last - a_rcvd + 60000) % 60000; }

/// @brief 最後に受け付けたフレームよりこのフレーム数以内だけ前の番号は, 遅れて届いた古いフレームとして受け付けない.
///        それより離れた番号は, PCが番号を振り直した(再起動など)とみなして受け付ける.
const int MRD_SEQ_LATE_FRAMES = 100;

#endif //__MERIDIAN_MAIN_FUNC__
