#ifndef __MERIDIAN_WIRE0_H__
#define __MERIDIAN_WIRE0_H__

// ヘッダファイルの読み込み
#include "config.h"
#include "main.h"

// ライブラリ導入
#include <Wire.h>


/// @brief Core0のセンサのタスクが, 読み終えた1組の値(ahrs.m_read)を ahrs.m_result に移す.
void mrd_wire0_publish_result(AhrsValue &a_ahrs) {
  portENTER_CRITICAL(&ahrs_mux);
  memcpy(a_ahrs.m_result, a_ahrs.m_read, sizeof(a_ahrs.m_result));
  a_ahrs.m_result_cnt++; // loop() が値が届き続けているか確かめる(mrd_gyro_stale_update)
  portEXIT_CRITICAL(&ahrs_mux);
}

/// @brief loop()が, 最新の1組の値(ahrs.m_result)を取り出す.
/// @param a_out 取り出し先(16個).
/// @param a_cnt m_result を更新した回数の取り出し先(nullptrなら取り出さない).
void mrd_wire0_take_result(AhrsValue &a_ahrs, float *a_out, uint32_t *a_cnt = nullptr) {
  portENTER_CRITICAL(&ahrs_mux);
  memcpy(a_out, a_ahrs.m_result, sizeof(a_ahrs.m_result));
  if (a_cnt != nullptr) {
    *a_cnt = a_ahrs.m_result_cnt;
  }
  portEXIT_CRITICAL(&ahrs_mux);
}

//==================================================================================================
//  I2C wire0 関連の処理
//==================================================================================================

//------------------------------------------------------------------------------------
//  初期設定
//------------------------------------------------------------------------------------

/// @brief Wire0 I2C通信を初期化し, 指定されたクロック速度で設定する.
/// @param a_i2c0_speed I2C通信のクロック速度.
/// @param a_pin_sda SDAのピン番号. 下記と合わせて省略可.
/// @param a_pin_scl SCLのピン番号. 上記と合わせて省略可.
bool mrd_wire0_init_i2c(int a_i2c0_speed, int a_pin_sda = -1, int a_pin_scl = -1) {
  Serial.print("Initializing wire0 I2C... ");
  if (a_pin_sda == -1 && a_pin_scl == -1) {
    Wire.begin();
  } else {
    Wire.begin(a_pin_sda, a_pin_scl);
  }
  Wire.setClock(a_i2c0_speed);
  return true;
}

/// @brief 指定したI2Cアドレスの機器が応答するかを調べる.
bool mrd_wire0_probe(uint8_t a_addr) {
  Wire.beginTransmission(a_addr);
  return Wire.endTransmission() == 0;
}

/// @brief I2C機器のレジスタ a_reg から a_len バイト書き込む.
bool mrd_wire0_write_regs(uint8_t a_addr, uint8_t a_reg, const uint8_t *a_data, uint8_t a_len) {
  Wire.beginTransmission(a_addr);
  Wire.write(a_reg);
  Wire.write(a_data, a_len);
  return Wire.endTransmission() == 0;
}

/// @brief I2C機器のレジスタ a_reg から a_len バイト続けて読む(リピーテッドスタート).
bool mrd_wire0_read_regs(uint8_t a_addr, uint8_t a_reg, uint8_t *a_buf, uint8_t a_len) {
  Wire.beginTransmission(a_addr);
  Wire.write(a_reg);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(a_addr, a_len) != a_len) {
    return false;
  }
  for (uint8_t i = 0; i < a_len; i++) {
    a_buf[i] = Wire.read();
  }
  return true;
}

/// @brief I2Cバスで応答した機器のアドレスを表示する(配線確認用).
void mrd_wire0_scan() {
  Serial.print("I2C devices found:");
  int cnt_tmp = 0;
  for (uint8_t addr_tmp = 1; addr_tmp < 127; addr_tmp++) {
    if (mrd_wire0_probe(addr_tmp)) {
      Serial.print(" 0x");
      Serial.print(addr_tmp, HEX);
      cnt_tmp++;
    }
  }
  Serial.println(cnt_tmp ? "" : " none");
}

/// @brief MPU6050/MPU9250のジャイロのゼロ点を, 静止時の平均値から補正する.
///        ライブラリのCalibrateGyro/CalibrateAccelは誤差が収まるまで終わらない(加速度はZ軸が真上の水平静止が前提).
///        ここでは回数を固定して起動が止まらないようにする. 動かしていると補正がずれるが, DMPの自動補正で徐々に追従する.
/// @param a_mpu MPU6050のインスタンス(DMP初期化後, ジャイロレンジ±2000deg/s).
void mrd_wire0_calib_mpu_gyro(MPU6050 &a_mpu) {
  const int samples_tmp = 200;
  Serial.print("Calibrating MPU gyro (keep the sensor still)... ");
  for (int pass_tmp = 0; pass_tmp < 2; pass_tmp++) {
    long sum_tmp[3] = {0, 0, 0};
    for (int n = 0; n < samples_tmp; n++) {
      int16_t g[3];
      a_mpu.getRotation(&g[0], &g[1], &g[2]);
      for (int i = 0; i < 3; i++) {
        sum_tmp[i] += g[i];
      }
      delay(2);
    }
    // ±2000deg/sの1LSBはオフセットレジスタ(±1000deg/s単位)の2LSB
    a_mpu.setXGyroOffset(constrain(a_mpu.getXGyroOffset() - sum_tmp[0] * 2 / samples_tmp, -32768, 32767));
    a_mpu.setYGyroOffset(constrain(a_mpu.getYGyroOffset() - sum_tmp[1] * 2 / samples_tmp, -32768, 32767));
    a_mpu.setZGyroOffset(constrain(a_mpu.getZGyroOffset() - sum_tmp[2] * 2 / samples_tmp, -32768, 32767));
  }
  a_mpu.resetFIFO();
  a_mpu.resetDMP();
  Serial.println("done.");
}

/// @brief MPU6050センサのDMP(デジタルモーションプロセッサ)を初期化し,
///        ジャイロスコープと加速度センサのオフセットを設定する.
/// @param a_ahrs AHRSの値を保持する構造体.
/// @return DMPの初期化が成功した場合はtrue, 失敗した場合はfalseを返す.
bool mrd_wire0_init_mpu6050_dmp(AhrsValue &a_ahrs) {
  // センサが応答しないままライブラリを呼ぶと, 読み込みごとに1秒待って起動が数分止まるため先に確認する
  if (mrd_wire0_probe(MPU6050_ADDRESS_AD0_LOW)) {
    a_ahrs.m_mpu6050 = MPU6050(MPU6050_ADDRESS_AD0_LOW);
  } else if (mrd_wire0_probe(MPU6050_ADDRESS_AD0_HIGH)) {
    a_ahrs.m_mpu6050 = MPU6050(MPU6050_ADDRESS_AD0_HIGH);
  } else {
    Serial.println("No MPU6050/MPU9250 detected at 0x68/0x69 ... Check your wiring (SDA/SCL pins)!");
    mrd_wire0_scan();
    return false;
  }
  Serial.print("MPU found (WHO_AM_I 0x");
  Serial.print(a_ahrs.m_mpu6050.getDeviceID() << 1, HEX);
  Serial.println("). Initializing DMP...");

  a_ahrs.m_mpu6050.initialize();
  a_ahrs.m_dev_status = a_ahrs.m_mpu6050.dmpInitialize();

  // 自分のセンサのオフセットをここに入れる(最小感度で換算した値)
  a_ahrs.m_mpu6050.setXAccelOffset(-1745);
  a_ahrs.m_mpu6050.setYAccelOffset(-1034);
  a_ahrs.m_mpu6050.setZAccelOffset(966);
  a_ahrs.m_mpu6050.setXGyroOffset(176);
  a_ahrs.m_mpu6050.setYGyroOffset(-6);
  a_ahrs.m_mpu6050.setZGyroOffset(-25);

  // 成功なら0が返る
  if (a_ahrs.m_dev_status == 0) {
    mrd_wire0_calib_mpu_gyro(a_ahrs.m_mpu6050); // 加速度の傾きはMCMD_SENSOR_ALL_CALIB(Set Zero)で補正
    a_ahrs.m_mpu6050.setDMPEnabled(true);
    a_ahrs.m_pkt_size = a_ahrs.m_mpu6050.dmpGetFIFOPacketSize();
    Serial.println("MPU6050 OK.");
    return true;
  }
  Serial.println("IMU/AHRS DMP Initialization FAILED!");
  return false;
}

// AK8963(MPU9250内蔵の磁気センサ)のレジスタ
#define AK8963_ADDR  0x0C // I2Cアドレス(MPU9250のI2Cバイパス経由)
#define AK8963_WIA   0x00 // デバイスID(0x48)
#define AK8963_ST1   0x02 // bit0:データレディ
#define AK8963_HXL   0x03 // 計測値 HXL〜HZH(リトルエンディアン), 続けてST2
#define AK8963_CNTL1 0x0A // 動作モード
#define AK8963_ASAX  0x10 // 感度補正値(Fuse ROM)

/// @brief AK8963のレジスタに1バイト書き込む.
bool mrd_wire0_ak8963_write(uint8_t a_reg, uint8_t a_data) {
  return mrd_wire0_write_regs(AK8963_ADDR, a_reg, &a_data, 1);
}

/// @brief AK8963のレジスタから連続して読み込む.
bool mrd_wire0_ak8963_read(uint8_t a_reg, uint8_t *a_data, uint8_t a_len) {
  return mrd_wire0_read_regs(AK8963_ADDR, a_reg, a_data, a_len);
}

/// @brief MPU9250センサを初期化する. 加速度・ジャイロはMPU6050互換のためMPU6050のDMPを使い,
///        磁気センサAK8963はI2Cバイパスで直接読む.
/// @param a_ahrs AHRSの値を保持する構造体.
/// @return DMPの初期化が成功した場合はtrue(磁気センサが無くてもtrue), 失敗した場合はfalseを返す.
bool mrd_wire0_init_mpu9250_dmp(AhrsValue &a_ahrs) {
  if (!mrd_wire0_init_mpu6050_dmp(a_ahrs)) {
    return false;
  }
  // DMPの初期化でI2Cマスタは無効になっているので, バイパスでAK8963をESP32のI2Cにつなぐ
  a_ahrs.m_mpu6050.setI2CMasterModeEnabled(false); // バイパスはI2Cマスタ無効時のみ有効
  a_ahrs.m_mpu6050.setI2CBypassEnabled(true);
  delay(10);
  uint8_t data_tmp[3];
  bool found_tmp = false;
  for (int retry_tmp = 0; retry_tmp < 5 && !found_tmp; retry_tmp++) {
    found_tmp = mrd_wire0_ak8963_read(AK8963_WIA, data_tmp, 1) && data_tmp[0] == 0x48;
    if (!found_tmp) {
      delay(20);
    }
  }
  if (!found_tmp) {
    // MPU9250として売られている基板には磁気センサの無いMPU6500(WHO_AM_I 0x70)のものがある
    Serial.println("No AK8963 (MPU9250 magnetometer) detected. mag_x,y,z will be 0.");
    Serial.print("I2C master: ");
    Serial.print(a_ahrs.m_mpu6050.getI2CMasterModeEnabled() ? "on" : "off");
    Serial.print(", bypass: ");
    Serial.println(a_ahrs.m_mpu6050.getI2CBypassEnabled() ? "on" : "off");
    mrd_wire0_scan(); // マスタoff, バイパスonで0x0Cが無ければ磁気センサ非搭載
    return true;
  }
  // 感度補正値の読み込み(Fuse ROMアクセスモード)
  mrd_wire0_ak8963_write(AK8963_CNTL1, 0x00);
  delay(10);
  mrd_wire0_ak8963_write(AK8963_CNTL1, 0x0F);
  delay(10);
  if (!mrd_wire0_ak8963_read(AK8963_ASAX, data_tmp, 3)) {
    data_tmp[0] = data_tmp[1] = data_tmp[2] = 128; // 補正なし
  }
  for (int i = 0; i < 3; i++) {
    // 16bit出力の感度 0.15uT/LSB に補正値を掛けておく
    a_ahrs.m_mag_scale[i] = 0.15f * (((float)data_tmp[i] - 128) / 256.0f + 1.0f);
  }
  mrd_wire0_ak8963_write(AK8963_CNTL1, 0x00);
  delay(10);
  mrd_wire0_ak8963_write(AK8963_CNTL1, 0x16); // 16bit出力, 連続測定モード2(100Hz)
  delay(10);
  a_ahrs.m_mag_available = true;
  Serial.println("AK8963 (MPU9250 magnetometer) mounted.");
  return true;
}

/// @brief BNO055センサを初期化する. データはセンサのタスク(mrd_wire0_core0_bno055_r)で読む.
/// @param a_ahrs AHRSの値を保持する構造体.
/// @return 初期化が成功した場合はtrue, それ以外の場合はfalseを返す.
bool mrd_wire0_init_bno055(AhrsValue &a_ahrs) {
  if (!a_ahrs.m_bno.begin()) {
    Serial.println("No BNO055 detected ... Check your wiring or I2C ADDR!");
    return false;
  }
  Serial.println("BNO055 mounted.");
  delay(50);
  a_ahrs.m_bno.setExtCrystalUse(false);
  delay(10);
  return true;
}

//------------------------------------------------------------------------------------
//  LSM6DSV16X (6軸: 加速度 + ジャイロ. 姿勢はセンサ内蔵の SFLP で計算する)
//------------------------------------------------------------------------------------
//
// レジスタを直接読み書きする小さなドライバ(ライブラリは使わない). 番地は ST のデータシートと公式ドライバ
// (lsm6dsv16x_reg.h) による. 秋月電子の AE-LSM6DSV16X は I2C で使うときジャンパー J2(0x6B) か J3(0x6A) を,
// I2Cのプルアップ抵抗が他にないときは J1 も短絡させる.
//
// SFLP(Sensor Fusion Low Power)は, センサが加速度とジャイロから姿勢(クォータニオン)を計算してFIFOに入れる機能.
// MPU6050 の DMP と同じ考え方. 磁気センサがないので, ヨーは時間とともに少しずつずれる.

const uint8_t LSM6_ADDR_LOW = 0x6A;  // SA0 = GND (AE-LSM6DSV16X: J3)
const uint8_t LSM6_ADDR_HIGH = 0x6B; // SA0 = VDD (AE-LSM6DSV16X: J2)
const uint8_t LSM6_ID = 0x70;        // WHO_AM_I の値

// 通常のレジスタ
const uint8_t LSM6_FUNC_CFG_ACCESS = 0x01; // bit7: 組み込み機能のレジスタ(下の LSM6_EMB_*)を読み書きする
const uint8_t LSM6_FIFO_CTRL4 = 0x0A;      // bit2-0: FIFOの動作モード
const uint8_t LSM6_WHO_AM_I = 0x0F;
const uint8_t LSM6_CTRL1 = 0x10;          // 加速度の動作モードと出力レート
const uint8_t LSM6_CTRL2 = 0x11;          // ジャイロの動作モードと出力レート
const uint8_t LSM6_CTRL3 = 0x12;          // bit6: BDU, bit2: IF_INC, bit0: SW_RESET
const uint8_t LSM6_CTRL6 = 0x15;          // bit3-0: ジャイロの測定レンジ
const uint8_t LSM6_CTRL8 = 0x17;          // bit1-0: 加速度の測定レンジ
const uint8_t LSM6_FIFO_STATUS1 = 0x1B;   // FIFOにたまっているデータの数(下位8ビット)
const uint8_t LSM6_OUT_TEMP_L = 0x20;     // ここから 温度(2), ジャイロ(6), 加速度(6) の14バイトが続く
const uint8_t LSM6_FIFO_DATA_OUT_TAG = 0x78; // ここから タグ(1), データ(6) の7バイトが続く

// 組み込み機能のレジスタ(LSM6_FUNC_CFG_ACCESS の bit7 を立てている間だけ読み書きできる)
const uint8_t LSM6_EMB_FUNC_EN_A = 0x04;      // bit1: SFLP を動かす
const uint8_t LSM6_EMB_FUNC_FIFO_EN_A = 0x44; // bit1: SFLP の姿勢(ゲーム回転ベクトル)をFIFOに入れる
const uint8_t LSM6_EMB_SFLP_ODR = 0x5E;       // bit5-3: SFLP の計算レート
const uint8_t LSM6_EMB_FUNC_INIT_A = 0x66;    // bit1: SFLP の計算をやり直す

// 設定値
const uint8_t LSM6_ODR_240HZ = 0x07;      // CTRL1/CTRL2: 高性能モード, 240Hz
const uint8_t LSM6_FS_G_2000DPS = 0x04;   // CTRL6: ±2000dps
const uint8_t LSM6_FS_XL_8G = 0x02;       // CTRL8: ±8g
const uint8_t LSM6_SFLP_120HZ = 0x03;     // SFLP_ODR: 120Hz (加速度・ジャイロの出力レート以下にする)
const uint8_t LSM6_FIFO_CONTINUOUS = 0x06; // FIFO_CTRL4: いっぱいになったら古いものから捨てる
const uint8_t LSM6_TAG_GAME_ROTATION = 0x13; // FIFOのタグ: SFLP の姿勢

// 測定値の換算(データシートの感度)
const float LSM6_ACC_MS2_PER_LSB = 0.244e-3f * 9.80665f; // ±8g: 0.244 mg/LSB を m/s^2 にする
const float LSM6_GYRO_DPS_PER_LSB = 0.070f;              // ±2000dps: 70 mdps/LSB
const float LSM6_TEMP_LSB_PER_DEGC = 256.0f;             // 温度: 25degC で 0

static uint8_t mrd_lsm6_addr = 0; // 見つかったI2Cアドレス(0なら未検出)
static float mrd_lsm6_gyro_bias[3] = {0, 0, 0}; // ジャイロのゼロ点(deg/s. 起動時に mrd_lsm6_calib_gyro で測る)
const uint8_t LSM6_OUTX_L_G = 0x22;             // ジャイロ x, y, z(6バイト)
const int LSM6_CALIB_SAMPLES = 200;             // ゼロ点を測るサンプル数(約5msごと. 約1秒)
const int LSM6_CALIB_TRIES = 3;                 // 動いていたときに測り直す回数
const float LSM6_CALIB_STILL_DPS = 3.0f;        // 静止とみなす揺れ(各軸の最大 - 最小, deg/s)

/// @brief LSM6DSV16X のレジスタに1バイト書き込む.
bool mrd_lsm6_write(uint8_t a_reg, uint8_t a_val) {
  return mrd_wire0_write_regs(mrd_lsm6_addr, a_reg, &a_val, 1);
}

/// @brief LSM6DSV16X のレジスタから続けて読む(CTRL3 の IF_INC で番地が自動で進む).
bool mrd_lsm6_read(uint8_t a_reg, uint8_t *a_buf, uint8_t a_len) {
  return mrd_wire0_read_regs(mrd_lsm6_addr, a_reg, a_buf, a_len);
}

/// @brief 組み込み機能のレジスタの一部のビットを書き換える(読んで, a_mask のビットだけ a_bits にして, 書き戻す).
bool mrd_lsm6_emb_update(uint8_t a_reg, uint8_t a_mask, uint8_t a_bits) {
  uint8_t val_tmp = 0;
  bool ok_tmp = mrd_lsm6_write(LSM6_FUNC_CFG_ACCESS, 0x80); // 組み込み機能のレジスタに切り替える
  ok_tmp = ok_tmp && mrd_lsm6_read(a_reg, &val_tmp, 1) &&
           mrd_lsm6_write(a_reg, uint8_t((val_tmp & ~a_mask) | (a_bits & a_mask)));
  return mrd_lsm6_write(LSM6_FUNC_CFG_ACCESS, 0x00) && ok_tmp; // 通常のレジスタに戻す(失敗しても戻す)
}

/// @brief 16ビットの浮動小数点数(半精度. SFLP のクォータニオン)を float に変換する.
///        符号1ビット, 指数5ビット, 仮数10ビット.
float mrd_lsm6_half_to_float(uint16_t a_half) {
  const int sign_tmp = (a_half & 0x8000) ? -1 : 1;
  const int exp_tmp = (a_half >> 10) & 0x1F;
  const int mant_tmp = a_half & 0x03FF;
  if (exp_tmp == 0) { // 0 に近い小さな数(非正規化数)
    return sign_tmp * ldexpf(mant_tmp, -24);
  }
  if (exp_tmp == 31) { // 無限大と NaN(姿勢では使われない)
    return 0.0f;
  }
  return sign_tmp * ldexpf(mant_tmp + 1024, exp_tmp - 25);
}

/// @brief LSM6DSV16X のジャイロのゼロ点を静止時の平均値で測り, mrd_lsm6_gyro_bias に入れる.
///        ジャイロのオフセットのレジスタがないので, 読んだ値から引く(mrd_lsm6_read_motion).
///        各軸の揺れが LSM6_CALIB_STILL_DPS を超えたら, 動いていたとみなして測り直す.
///        LSM6_CALIB_TRIES 回とも動いていたらゼロ点は0のまま(間違ったゼロ点だとジャイロ補正がずっとずれるため).
///        SFLP の姿勢はセンサが自分でゼロ点を補正するので, これはジャイロの値(ahrs.m_read[3..5])だけに使う.
/// @return ゼロ点を測れた場合はtrue.
bool mrd_lsm6_calib_gyro() {
  Serial.print("Calibrating LSM6DSV16X gyro (keep the sensor still)... ");
  mrd_lsm6_gyro_bias[0] = mrd_lsm6_gyro_bias[1] = mrd_lsm6_gyro_bias[2] = 0;
  delay(100); // ジャイロが動き出して値が落ち着くまで(起動時間 約70ms)
  for (int t = 0; t < LSM6_CALIB_TRIES; t++) {
    float sum_tmp[3] = {0, 0, 0};
    float min_tmp[3] = {1e9f, 1e9f, 1e9f};
    float max_tmp[3] = {-1e9f, -1e9f, -1e9f};
    int n_tmp = 0;
    for (int k = 0; k < LSM6_CALIB_SAMPLES; k++) {
      uint8_t buf_tmp[6];
      if (mrd_lsm6_read(LSM6_OUTX_L_G, buf_tmp, sizeof(buf_tmp))) {
        for (int i = 0; i < 3; i++) {
          const float dps_tmp = int16_t(buf_tmp[i * 2] | (buf_tmp[i * 2 + 1] << 8)) * LSM6_GYRO_DPS_PER_LSB;
          sum_tmp[i] += dps_tmp;
          min_tmp[i] = min(min_tmp[i], dps_tmp);
          max_tmp[i] = max(max_tmp[i], dps_tmp);
        }
        n_tmp++;
      }
      delay(5); // 240Hz の出力レートより少し長く(同じ値を続けて読まない)
    }
    if (n_tmp < LSM6_CALIB_SAMPLES / 2) {
      break; // I2Cエラー
    }
    bool still_tmp = true;
    for (int i = 0; i < 3; i++) {
      still_tmp = still_tmp && (max_tmp[i] - min_tmp[i] <= LSM6_CALIB_STILL_DPS);
    }
    if (still_tmp) {
      for (int i = 0; i < 3; i++) {
        mrd_lsm6_gyro_bias[i] = sum_tmp[i] / n_tmp;
      }
      Serial.printf("done (x %.2f, y %.2f, z %.2f deg/s).\n", mrd_lsm6_gyro_bias[0], mrd_lsm6_gyro_bias[1],
                    mrd_lsm6_gyro_bias[2]);
      return true;
    }
  }
  Serial.println("\nWARNING: LSM6DSV16X gyro zero not set (the sensor was moving, or I2C error). Gyro values keep the offset.");
  return false;
}

/// @brief LSM6DSV16X を探して初期化し, SFLP(姿勢の計算)を動かす.
/// @return 初期化できればtrue.
bool mrd_wire0_init_lsm6dsv16x() {
  const uint8_t addrs_tmp[2] = {LSM6_ADDR_HIGH, LSM6_ADDR_LOW};
  mrd_lsm6_addr = 0;
  for (uint8_t addr_tmp : addrs_tmp) {
    uint8_t id_tmp = 0;
    mrd_lsm6_addr = addr_tmp;
    if (mrd_lsm6_read(LSM6_WHO_AM_I, &id_tmp, 1) && id_tmp == LSM6_ID) {
      break;
    }
    mrd_lsm6_addr = 0;
  }
  if (mrd_lsm6_addr == 0) {
    Serial.println("No LSM6DSV16X detected ... Check the wiring and the I2C jumper (J2: 0x6B or J3: 0x6A).");
    mrd_wire0_scan();
    return false;
  }

  mrd_lsm6_write(LSM6_CTRL3, 0x01); // ソフトウェアリセット(前回の設定を消す)
  delay(10);
  bool ok_tmp = mrd_lsm6_write(LSM6_CTRL3, 0x44);       // BDU(値の上下バイトをそろえる) + IF_INC
  ok_tmp = ok_tmp && mrd_lsm6_write(LSM6_CTRL6, LSM6_FS_G_2000DPS);
  ok_tmp = ok_tmp && mrd_lsm6_write(LSM6_CTRL8, LSM6_FS_XL_8G);
  ok_tmp = ok_tmp && mrd_lsm6_write(LSM6_CTRL1, LSM6_ODR_240HZ);
  ok_tmp = ok_tmp && mrd_lsm6_write(LSM6_CTRL2, LSM6_ODR_240HZ);
  // SFLP: 計算レートを決め, 結果をFIFOに入れるようにしてから動かし, 計算を初めからやり直す
  ok_tmp = ok_tmp && mrd_lsm6_emb_update(LSM6_EMB_SFLP_ODR, 0x38, LSM6_SFLP_120HZ << 3); // bit5-3
  ok_tmp = ok_tmp && mrd_lsm6_emb_update(LSM6_EMB_FUNC_FIFO_EN_A, 0x02, 0x02);
  ok_tmp = ok_tmp && mrd_lsm6_emb_update(LSM6_EMB_FUNC_EN_A, 0x02, 0x02);
  ok_tmp = ok_tmp && mrd_lsm6_emb_update(LSM6_EMB_FUNC_INIT_A, 0x02, 0x02);
  ok_tmp = ok_tmp && mrd_lsm6_write(LSM6_FIFO_CTRL4, LSM6_FIFO_CONTINUOUS);
  if (!ok_tmp) {
    Serial.println("LSM6DSV16X: setting failed (I2C error).");
    return false;
  }
  Serial.printf("LSM6DSV16X mounted (I2C 0x%02X).\n", mrd_lsm6_addr);
  mrd_lsm6_calib_gyro(); // ゼロ点が測れなくても(0のまま)センサは使う
  return true;
}

//------------------------------------------------------------------------------------
//  INA226 (電流・電圧センサ. I2C0. ライブラリを使わずレジスタを直接読む. 値は上位バイトが先)
//------------------------------------------------------------------------------------

const uint8_t INA226_REG_CFG = 0x00;    // 設定
const uint8_t INA226_REG_SHUNT = 0x01;  // シャント抵抗の電圧(符号付き, 2.5uV/LSB)
const uint8_t INA226_REG_BUS = 0x02;    // バスの電圧(1.25mV/LSB)
const uint8_t INA226_REG_MFG_ID = 0xFE; // メーカーID(0x5449 = "TI")
const uint16_t INA226_MFG_TI = 0x5449;
// 連続測定(シャントとバス), 変換時間1.1msずつ, 4回平均. 約8.8msごとに新しい値になる(INA226_INTERVAL の既定10msに合わせる).
const uint16_t INA226_CFG_VAL = 0x4000 | (0b001 << 9) | (0b100 << 6) | (0b100 << 3) | 0b111;
const float INA226_SHUNT_UV_PER_LSB = 2.5f;
const float INA226_BUS_MV_PER_LSB = 1.25f;

/// @brief INA226 のレジスタ(16ビット)に書き込む.
bool mrd_ina226_write(uint8_t a_reg, uint16_t a_val) {
  const uint8_t data_tmp[2] = {uint8_t(a_val >> 8), uint8_t(a_val & 0xFF)}; // 上位バイトから
  return mrd_wire0_write_regs(uint8_t(INA226_ADDR), a_reg, data_tmp, 2);
}

/// @brief INA226 のレジスタ(16ビット)を読む.
bool mrd_ina226_read(uint8_t a_reg, uint16_t &a_val) {
  uint8_t data_tmp[2];
  if (!mrd_wire0_read_regs(uint8_t(INA226_ADDR), a_reg, data_tmp, 2)) {
    return false;
  }
  a_val = uint16_t((data_tmp[0] << 8) | data_tmp[1]); // 上位バイトから
  return true;
}

/// @brief INA226 のレジスタの値を電圧(V)と電流(mA)にする.
/// @param a_bus_raw バスの電圧のレジスタの値.
/// @param a_shunt_raw シャント抵抗の電圧のレジスタの値(符号付き).
/// @param a_shunt_mohm シャント抵抗(mΩ).
/// @param a_volt 電圧(V)の格納先.
/// @param a_milliamp 電流(mA)の格納先.
void mrd_ina226_convert(uint16_t a_bus_raw, int16_t a_shunt_raw, float a_shunt_mohm, float &a_volt, float &a_milliamp) {
  a_volt = a_bus_raw * INA226_BUS_MV_PER_LSB * 0.001f;
  // I[mA] = V[uV] / R[mOhm] (uV / mOhm = mA)
  a_milliamp = (a_shunt_mohm > 0) ? a_shunt_raw * INA226_SHUNT_UV_PER_LSB / a_shunt_mohm : 0.0f;
}

/// @brief INA226 を探して初期化する(MOUNT_INA226 が1のとき. I2C0は mrd_wire0_setup() で開始済み).
/// @return 見つかって設定できればtrue.
bool mrd_wire0_init_ina226() {
  uint16_t id_tmp = 0;
  if (!mrd_ina226_read(INA226_REG_MFG_ID, id_tmp) || id_tmp != INA226_MFG_TI) {
    Serial.printf("No INA226 detected at I2C 0x%02X ... Check the wiring and INA226_ADDR.\n", int(INA226_ADDR));
    return false;
  }
  if (!mrd_ina226_write(INA226_REG_CFG, INA226_CFG_VAL)) {
    Serial.println("INA226: setting failed (I2C error).");
    return false;
  }
  Serial.printf("INA226 mounted (I2C 0x%02X, shunt %.1f mOhm).\n", int(INA226_ADDR), float(INA226_SHUNT_MOHM));
  return true;
}

/// @brief Core0のセンサのタスクから毎回呼ぶ. INA226_INTERVAL ごとに INA226 を読み, ina226 に入れる.
///        IMUと同じタスクで読むので I2C0 を取り合わない. 読めなかった回は前の値のまま.
void mrd_wire0_poll_ina226() {
  if (!MOUNT_INA226 || !ina226.m_mounted) {
    return;
  }
  const unsigned long now_tmp = millis();
  if (now_tmp - ina226.m_last_ms < (unsigned long)INA226_INTERVAL) {
    return;
  }
  ina226.m_last_ms = now_tmp;
  uint16_t bus_tmp = 0;
  uint16_t shunt_tmp = 0;
  if (!mrd_ina226_read(INA226_REG_BUS, bus_tmp) || !mrd_ina226_read(INA226_REG_SHUNT, shunt_tmp)) {
    return;
  }
  float volt_tmp = 0;
  float milliamp_tmp = 0;
  mrd_ina226_convert(bus_tmp, int16_t(shunt_tmp), INA226_SHUNT_MOHM, volt_tmp, milliamp_tmp);
  portENTER_CRITICAL(&ahrs_mux);
  ina226.m_volt = volt_tmp;
  ina226.m_milliamp = milliamp_tmp;
  portEXIT_CRITICAL(&ahrs_mux);
}

/// @brief INA226 だけを読むタスク(IMUのタスクがないとき. main.cpp の setup() で開始する).
void mrd_wire0_core0_ina226_r(void *a_args) {
  while (1) {
    mrd_wire0_poll_ina226();
    delay(INA226_INTERVAL);
  }
}

/// @brief INA226 の値をMeridimの [86](電圧 V×100) と [87](電流 mA) に入れる. int16の範囲で止める.
///        MOUNT_INA226 が0なら何もしない(PCからの値のまま). 見つからなかったときは0.
void mrd_meriput90_ina226(Meridim90Union &a_meridim) {
  if (!MOUNT_INA226) {
    return;
  }
  portENTER_CRITICAL(&ahrs_mux);
  const float volt_tmp = ina226.m_mounted ? ina226.m_volt : 0.0f;
  const float milliamp_tmp = ina226.m_mounted ? ina226.m_milliamp : 0.0f;
  portEXIT_CRITICAL(&ahrs_mux);
  a_meridim.sval[MRD_USERDATA_86] = short(constrain(lroundf(volt_tmp * 100.0f), -32767L, 32767L));
  a_meridim.sval[MRD_USERDATA_87] = short(constrain(lroundf(milliamp_tmp), -32767L, 32767L));
}

/// @brief config.h の MOUNT_IMUAHRS で選んだセンサを初期化する(MPU6050, MPU9250, BNO055, LSM6DSV16X).
///        MOUNT_IMUAHRS は定数なので, 選んでいないセンサの初期化はビルドで取り除かれる(フラッシュを使わない).
/// @param a_i2c0_speed I2C通信のクロック速度.
/// @param a_ahrs AHRSの値を保持する構造体.
/// @param a_pin_sda SDAのピン番号. 下記と合わせて省略可.
/// @param a_pin_scl SCLのピン番号. 上記と合わせて省略可.
/// @return センサが正しく初期化された場合はtrueを, そうでない場合はfalseを返す.
bool mrd_wire0_setup(int a_i2c0_speed, AhrsValue &a_ahrs, int a_pin_sda = -1, int a_pin_scl = -1) {
  if (MOUNT_IMUAHRS != NO_IMU || MOUNT_INA226) // 何らかのセンサを搭載(INA226 も同じ I2C0)
  {
    mrd_wire0_init_i2c(a_i2c0_speed, a_pin_sda, a_pin_scl); // -1, -1 ならデフォルトのピン
  }

  switch (MOUNT_IMUAHRS) {
  case MPU6050_IMU:
    return mrd_wire0_init_mpu6050_dmp(a_ahrs);
  case MPU9250_IMU:
    return mrd_wire0_init_mpu9250_dmp(a_ahrs);
  case BNO055_AHRS:
    return mrd_wire0_init_bno055(a_ahrs);
  case LSM6DSV16X_IMU:
    return mrd_wire0_init_lsm6dsv16x();
  default:
    break;
  }
  Serial.println("No IMU/AHRS sensor mounted.");
  return false;
}

//------------------------------------------------------------------------------------
//  センサデータの取得処理
//------------------------------------------------------------------------------------

/// @brief 角度を-180以上180未満に収める.
/// @param a_deg 角度(度)
/// @return -180 <= 戻り値 < 180 の角度
float mrd_wire0_wrap180(float a_deg) {
  while (a_deg >= 180) {
    a_deg -= 360;
  }
  while (a_deg < -180) {
    a_deg += 360;
  }
  return a_deg;
}

/// @brief センサの姿勢(ロール・ピッチ・ヨー)を保持し, MCMD_SENSOR_YAW_CALIB / MCMD_SENSOR_ALL_CALIB の原点を
///        差し引いて ahrs.m_read[12..14] に入れる(全センサで共通).
/// @param a_ahrs AHRSの値を保持する構造体.
/// @param a_roll ロール(度).
/// @param a_pitch ピッチ(度).
/// @param a_yaw ヨー(度).
void mrd_wire0_apply_origins(AhrsValue &a_ahrs, float a_roll, float a_pitch, float a_yaw) {
  // 原点は loop() 側(Core1)のコマンドが書き換えるので, 3軸の値と原点をまとめて ahrs_mux で守る
  portENTER_CRITICAL(&ahrs_mux);
  a_ahrs.m_roll_source = a_roll;
  a_ahrs.m_pitch_source = a_pitch;
  a_ahrs.m_yaw_source = a_yaw;
  a_ahrs.m_read[12] = mrd_wire0_wrap180(a_ahrs.m_roll_source - a_ahrs.m_roll_origin);
  a_ahrs.m_read[13] = mrd_wire0_wrap180(a_ahrs.m_pitch_source - a_ahrs.m_pitch_origin);
  a_ahrs.m_read[14] = mrd_wire0_wrap180(a_ahrs.m_yaw_source - a_ahrs.m_yaw_origin);
  portEXIT_CRITICAL(&ahrs_mux);
}

/// @brief bno055から1組の値を読み, ahrs.m_read に入れて ahrs.m_result に移す.
/// @param a_ahrs AHRSの値を保持する構造体.
void mrd_wire0_read_bno055(AhrsValue &a_ahrs) {
  // 加速度センサ値の取得 - VECTOR_ACCELEROMETER - m/s^2
  imu::Vector<3> acc_tmp = a_ahrs.m_bno.getVector(Adafruit_BNO055::VECTOR_ACCELEROMETER);
  a_ahrs.m_read[0] = (float)acc_tmp.x();
  a_ahrs.m_read[1] = (float)acc_tmp.y();
  a_ahrs.m_read[2] = (float)acc_tmp.z();

  // ジャイロセンサ値の取得 - VECTOR_GYROSCOPE - deg/s (Adafruit_BNO055: 1dps = 16 LSB)
  imu::Vector<3> gyro_tmp = a_ahrs.m_bno.getVector(Adafruit_BNO055::VECTOR_GYROSCOPE);
  a_ahrs.m_read[3] = gyro_tmp.x();
  a_ahrs.m_read[4] = gyro_tmp.y();
  a_ahrs.m_read[5] = gyro_tmp.z();

  // 磁力センサ値の取得 - VECTOR_MAGNETOMETER - uT
  imu::Vector<3> mag_tmp = a_ahrs.m_bno.getVector(Adafruit_BNO055::VECTOR_MAGNETOMETER);
  a_ahrs.m_read[6] = mag_tmp.x();
  a_ahrs.m_read[7] = mag_tmp.y();
  a_ahrs.m_read[8] = mag_tmp.z();

  // センサフュージョンによる方向推定値 - VECTOR_EULER - degrees (ロール = y, ピッチ = z, ヨー = x)
  imu::Vector<3> euler_tmp = a_ahrs.m_bno.getVector(Adafruit_BNO055::VECTOR_EULER);
  mrd_wire0_apply_origins(a_ahrs, euler_tmp.y(), euler_tmp.z(), euler_tmp.x());
  // 温度の取得 - degC
  a_ahrs.m_read[15] = (float)a_ahrs.m_bno.getTemp();

  a_ahrs.m_ypr[0] = a_ahrs.m_read[14];
  a_ahrs.m_ypr[1] = a_ahrs.m_read[13];
  a_ahrs.m_ypr[2] = a_ahrs.m_read[12];
  mrd_wire0_publish_result(a_ahrs); // loop() 用にそろった1組を移す
}

/// @brief bno055からI2C経由でデータを読み取るタスク. IMUAHRS_INTERVAL の間隔で実行する.
void mrd_wire0_core0_bno055_r(void *a_args) {
  while (1) {
    mrd_wire0_read_bno055(ahrs);
    mrd_wire0_poll_ina226(); // 同じI2C0のINA226も読む(INA226_INTERVAL ごと)
    delay(IMUAHRS_INTERVAL);
  }
}

/// @brief AK8963の計測値をMPU9250の加速度・ジャイロと同じ座標軸に揃えてa_ahrs.m_read に格納する.
///        AK8963のX,YはMPU9250のY,Xに対応し, Zは逆向き.
void mrd_wire0_read_ak8963(AhrsValue &a_ahrs) {
  uint8_t data_tmp[7];
  if (!a_ahrs.m_mag_available) {
    return;
  }
  if (!mrd_wire0_ak8963_read(AK8963_ST1, data_tmp, 1) || !(data_tmp[0] & 0x01)) {
    return; // 新しいデータなし
  }
  if (!mrd_wire0_ak8963_read(AK8963_HXL, data_tmp, 7)) { // ST2まで読むと次の計測に進む
    return;
  }
  if (data_tmp[6] & 0x08) {
    return; // 磁気センサのオーバーフロー
  }
  float mx = (int16_t)(data_tmp[1] << 8 | data_tmp[0]) * a_ahrs.m_mag_scale[0];
  float my = (int16_t)(data_tmp[3] << 8 | data_tmp[2]) * a_ahrs.m_mag_scale[1];
  float mz = (int16_t)(data_tmp[5] << 8 | data_tmp[4]) * a_ahrs.m_mag_scale[2];
  a_ahrs.m_read[6] = my;  // mag_x - uT
  a_ahrs.m_read[7] = mx;  // mag_y - uT
  a_ahrs.m_read[8] = -mz; // mag_z - uT
}

/// @brief MPU6050 / MPU9250 の温度(degC).
float mrd_wire0_mpu_temp(AhrsValue &a_ahrs) {
  if (MOUNT_IMUAHRS == MPU9250_IMU) {
    return a_ahrs.m_mpu6050.getTemperature() / 333.87f + 21.0f;
  }
  return a_ahrs.m_mpu6050.getTemperature() / 340.0f + 36.53f;
}

/// @brief AHRSセンサからI2C経由でデータを読み取る. MPU6050, MPU9250(加速度・ジャイロはMPU6050互換, 磁気はAK8963)に対応.
///        値はBNO055と同じ単位(m/s^2, deg/s, uT, degC)で ahrs.m_read に入れ,
///        1組読み終えるごとに ahrs.m_result にコピーする(ahrs_mux で保護).
/// @return 新しいデータを読めた場合はtrue.
bool mrd_wire0_read_ahrs_i2c(AhrsValue &a_ahrs) {

  if (mrd_imu_is_mpu(MOUNT_IMUAHRS)) {                                 // MPU6050, MPU9250
    if (a_ahrs.m_mpu6050.dmpGetCurrentFIFOPacket(a_ahrs.m_fifo_buf)) { // 新しいデータを取得
      a_ahrs.m_mpu6050.dmpGetQuaternion(&a_ahrs.m_q, a_ahrs.m_fifo_buf);
      a_ahrs.m_mpu6050.dmpGetGravity(&a_ahrs.m_gravity, &a_ahrs.m_q);
      a_ahrs.m_mpu6050.dmpGetYawPitchRoll(a_ahrs.m_ypr, &a_ahrs.m_q, &a_ahrs.m_gravity);

      // 加速度 - m/s^2 (DMPのFIFO: 1g = 8192 LSB)
      a_ahrs.m_mpu6050.dmpGetAccel(&a_ahrs.m_aa, a_ahrs.m_fifo_buf);
      a_ahrs.m_read[0] = a_ahrs.m_aa.x * (9.80665f / 8192.0f);
      a_ahrs.m_read[1] = a_ahrs.m_aa.y * (9.80665f / 8192.0f);
      a_ahrs.m_read[2] = a_ahrs.m_aa.z * (9.80665f / 8192.0f);

      // ジャイロ - deg/s (DMPのレンジ±2000deg/s: 1dps = 16.4 LSB)
      a_ahrs.m_mpu6050.dmpGetGyro(&a_ahrs.m_gyro, a_ahrs.m_fifo_buf);
      a_ahrs.m_read[3] = a_ahrs.m_gyro.x / 16.4f;
      a_ahrs.m_read[4] = a_ahrs.m_gyro.y / 16.4f;
      a_ahrs.m_read[5] = a_ahrs.m_gyro.z / 16.4f;

      // 磁気 - uT (MPU6050は磁気センサなしのため0)
      if (MOUNT_IMUAHRS == MPU9250_IMU) {
        mrd_wire0_read_ak8963(a_ahrs);
      } else {
        a_ahrs.m_read[6] = 0;
        a_ahrs.m_read[7] = 0;
        a_ahrs.m_read[8] = 0;
      }

      // DMPが推定した重力の向き
      a_ahrs.m_read[9] = a_ahrs.m_gravity.x;
      a_ahrs.m_read[10] = a_ahrs.m_gravity.y;
      a_ahrs.m_read[11] = a_ahrs.m_gravity.z;

      // DMPが推定した姿勢(ypr: ヨー, ピッチ, ロール. 単位rad)
      mrd_wire0_apply_origins(a_ahrs, a_ahrs.m_ypr[2] * 180 / M_PI, a_ahrs.m_ypr[1] * 180 / M_PI, a_ahrs.m_ypr[0] * 180 / M_PI);

      a_ahrs.m_read[15] = mrd_wire0_mpu_temp(a_ahrs); // 温度 - degC

      mrd_wire0_publish_result(a_ahrs); // loop() 用にそろった1組を移す
      return true;
    } else {
      return false;
    }
  }
  return false;
}

/// @brief LSM6DSV16X の温度, ジャイロ, 加速度を読み, ahrs.m_read に入れる(磁気は0).
///        14バイト, 各2バイトの符号付き整数, 下位バイトが先. ジャイロは起動時に測ったゼロ点を引く.
/// @return 読めればtrue.
bool mrd_lsm6_read_motion(AhrsValue &a_ahrs) {
  uint8_t buf_tmp[14];
  if (!mrd_lsm6_read(LSM6_OUT_TEMP_L, buf_tmp, sizeof(buf_tmp))) {
    return false;
  }
  int16_t raw_tmp[7];
  for (int i = 0; i < 7; i++) {
    raw_tmp[i] = int16_t(buf_tmp[i * 2] | (buf_tmp[i * 2 + 1] << 8));
  }
  for (int i = 0; i < 3; i++) {
    a_ahrs.m_read[3 + i] = raw_tmp[1 + i] * LSM6_GYRO_DPS_PER_LSB - mrd_lsm6_gyro_bias[i]; // ジャイロ x, y, z - deg/s
    a_ahrs.m_read[i] = raw_tmp[4 + i] * LSM6_ACC_MS2_PER_LSB;      // 加速度 x, y, z - m/s^2
    a_ahrs.m_read[6 + i] = 0;                                      // 磁気センサなし
  }
  a_ahrs.m_read[15] = 25.0f + raw_tmp[0] / LSM6_TEMP_LSB_PER_DEGC; // 温度 - degC
  return true;
}

/// @brief FIFO にたまった SFLP の姿勢を全部読み, いちばん新しいもの(x, y, z)を返す.
///        途中で止めると, IMUAHRS_INTERVAL が長いとき(約267ms以上. SFLP 120Hz で1回に32個を超える)読み残しが増え,
///        FIFO がいっぱいになると古い姿勢を使い続けるため全部読む. 数は9ビット(最大511個).
/// @return 新しい姿勢があればtrue.
bool mrd_lsm6_drain_sflp(float &a_qx, float &a_qy, float &a_qz) {
  uint8_t status_tmp[2];
  int cnt_tmp = 0;
  if (mrd_lsm6_read(LSM6_FIFO_STATUS1, status_tmp, 2)) {
    cnt_tmp = status_tmp[0] | ((status_tmp[1] & 0x01) << 8); // 9ビット
  }
  bool got_tmp = false;
  for (int k = 0; k < cnt_tmp; k++) {
    uint8_t item_tmp[7]; // タグ(bit7-3が種類), x, y, z(各2バイトの半精度浮動小数点数)
    if (!mrd_lsm6_read(LSM6_FIFO_DATA_OUT_TAG, item_tmp, sizeof(item_tmp))) {
      break;
    }
    if ((item_tmp[0] >> 3) == LSM6_TAG_GAME_ROTATION) {
      a_qx = mrd_lsm6_half_to_float(item_tmp[1] | (item_tmp[2] << 8));
      a_qy = mrd_lsm6_half_to_float(item_tmp[3] | (item_tmp[4] << 8));
      a_qz = mrd_lsm6_half_to_float(item_tmp[5] | (item_tmp[6] << 8));
      got_tmp = true;
    }
  }
  return got_tmp;
}

/// @brief 姿勢が続けて届かないときに1回だけ知らせる(SFLP が動いていないと, ロール・ピッチ・ヨーが変わらないため).
///        届けばまた数え直す.
void mrd_lsm6_note_sflp(bool a_got) {
  static int missing_reads_tmp = 0; // 新しい姿勢が届かなかった読み取りの回数(続けて)
  if (a_got) {
    missing_reads_tmp = 0;
  } else if (++missing_reads_tmp == 100) {
    Serial.printf("WARNING: LSM6DSV16X: no attitude (SFLP) data for %d ms. Roll/pitch/yaw are not updated.\n",
                  100 * IMUAHRS_INTERVAL);
  }
}

/// @brief クォータニオン(w, x, y, z)から重力の向きとロール・ピッチ・ヨーを計算し, ahrs.m_read に入れる.
///        送られてくるのは x, y, z だけ. 長さ1のクォータニオンなので w = sqrt(1 - x^2 - y^2 - z^2).
void mrd_lsm6_apply_quat(AhrsValue &a_ahrs, float a_qx, float a_qy, float a_qz) {
  float sum_tmp = a_qx * a_qx + a_qy * a_qy + a_qz * a_qz;
  if (sum_tmp > 1.0f) { // 丸めの誤差で1を少し超えたとき
    const float n_tmp = sqrtf(sum_tmp);
    a_qx /= n_tmp;
    a_qy /= n_tmp;
    a_qz /= n_tmp;
    sum_tmp = 1.0f;
  }
  const float qw = sqrtf(1.0f - sum_tmp);
  // 重力の向き(単位ベクトル. MPU6050のDMPと同じ)
  a_ahrs.m_read[9] = 2 * (a_qx * a_qz - qw * a_qy);
  a_ahrs.m_read[10] = 2 * (qw * a_qx + a_qy * a_qz);
  a_ahrs.m_read[11] = qw * qw - a_qx * a_qx - a_qy * a_qy + a_qz * a_qz;
  // ロール(X), ピッチ(Y), ヨー(Z). 単位は度(Z-Y-Xの順)
  const float sinp_tmp = constrain(2 * (qw * a_qy - a_qz * a_qx), -1.0f, 1.0f);
  mrd_wire0_apply_origins(a_ahrs, atan2f(2 * (qw * a_qx + a_qy * a_qz), 1 - 2 * (a_qx * a_qx + a_qy * a_qy)) * RAD_TO_DEG,
                          asinf(sinp_tmp) * RAD_TO_DEG, atan2f(2 * (qw * a_qz + a_qx * a_qy), 1 - 2 * (a_qy * a_qy + a_qz * a_qz)) * RAD_TO_DEG);
}

/// @brief LSM6DSV16X から1組の値を読み, ahrs.m_read に入れて ahrs.m_result に移す.
///        単位はほかのセンサと同じ(m/s^2, deg/s, degC). 磁気は 0. 姿勢は SFLP のクォータニオンから計算する.
/// @return 加速度などを読めればtrue.
bool mrd_wire0_read_lsm6dsv16x(AhrsValue &a_ahrs) {
  if (!mrd_lsm6_read_motion(a_ahrs)) {
    return false;
  }
  float qx = 0, qy = 0, qz = 0;
  const bool got_tmp = mrd_lsm6_drain_sflp(qx, qy, qz);
  mrd_lsm6_note_sflp(got_tmp);
  if (got_tmp) { // 姿勢は新しい姿勢が来たときだけ更新する
    mrd_lsm6_apply_quat(a_ahrs, qx, qy, qz);
  }
  mrd_wire0_publish_result(a_ahrs); // loop() 用にそろった1組を移す
  return true;
}

/// @brief MPU6050, MPU9250, LSM6DSV16XからI2C経由でデータを読み取るタスク. IMUAHRS_INTERVAL の間隔で実行する.
void mrd_wire0_core0_mpu_r(void *a_args) {
  while (1) {
    if (MOUNT_IMUAHRS == LSM6DSV16X_IMU) {
      mrd_wire0_read_lsm6dsv16x(ahrs);
    } else {
      mrd_wire0_read_ahrs_i2c(ahrs);
    }
    mrd_wire0_poll_ina226(); // 同じI2C0のINA226も読む(INA226_INTERVAL ごと)
    delay(IMUAHRS_INTERVAL);
  }
}

//------------------------------------------------------------------------------------
//  meriput
//------------------------------------------------------------------------------------

/// @brief 計測したAHRSのデータをMeridimに書き込む.
/// @param a_meridim Meridim配列の共用体.
/// @param a_ahrs_result AHRSから読み取った結果の配列(mrd_wire0_take_result で取り出したもの).
/// @param a_type センサのタイプ(MPU6050, MPU9250, BNO055, LSM6DSV16X).
/// @return 書き込んだ場合はtrue, 知らないタイプならfalseを返す.
/// @note 書き込み先は [2]-[10] 加速度・ジャイロ・磁気の x, y, z, [11] 温度, [12]-[14] ロール・ピッチ・ヨー.
bool mrd_meriput90_ahrs(Meridim90Union &a_meridim, float a_ahrs_result[], int a_type) {
  if (mrd_imu_known(a_type)) {
    for (int i = 0; i < 9; i++) { // 加速度, ジャイロ, 磁気の x, y, z
      a_meridim.sval[MRD_ACC_X + i] = mrd.float2HfShort(a_ahrs_result[i]);
    }
    a_meridim.sval[MRD_TEMP] = mrd.float2HfShort(a_ahrs_result[15]);      // 温度
    a_meridim.sval[MRD_DIR_ROLL] = mrd.float2HfShort(a_ahrs_result[12]);  // DMP_ROLL推定値
    a_meridim.sval[MRD_DIR_PITCH] = mrd.float2HfShort(a_ahrs_result[13]); // DMP_PITCH推定値
    a_meridim.sval[MRD_DIR_YAW] = mrd.float2HfShort(a_ahrs_result[14]);   // DMP_YAW推定値
    return true;
  }
  return false;
}

#endif // __MERIDIAN_WIRE0_H__
