#ifndef __MERIDIAN_SD_H__
#define __MERIDIAN_SD_H__

// ヘッダファイルの読み込み
#include "config.h"
#include "main.h"

// ライブラリ導入
#include <SD.h> // SDカード用

//==================================================================================================
//  SDメモリ 関連の処理
//==================================================================================================

//------------------------------------------------------------------------------------
//  初期化処理
//------------------------------------------------------------------------------------

/// @brief SDカードを初期化する.
/// @param a_sd_mount SDカードを使うか.
/// @param a_cs_pin SDカードのチップセレクトピン番号.
/// @return 初期化できればtrue. 失敗, またはSDカードを使わない場合はfalse.
bool mrd_sd_init(bool a_sd_mount, int a_cs_pin) {
  if (a_sd_mount) {
    Serial.print("Initializing SD card... ");
    if (!SD.begin(a_cs_pin)) {
      Serial.println("Card failed, or not present.");
      return false;
    }
    Serial.println("OK.");
    return true;
  }
  Serial.println("SD not mounted.");
  return false;
}

//------------------------------------------------------------------------------------
//  リードライトテスト
//------------------------------------------------------------------------------------

/// @brief SDカードの読み書きをテストする. SDカードを使い, 読み書きのチェックを指定したときだけ行う.
///        書いた4桁の数を読み戻して比べる.
/// @param a_sd_mount SDカードを使うか.
/// @param a_sd_ck_rw 読み書きをチェックするか.
/// @return 読み戻した値が書いた値と同じならtrue. 行わなかった, ファイルを開けなかった, 違った場合はfalse.
bool mrd_sd_ck(bool a_sd_mount, bool a_sd_ck_rw) {
  if (!a_sd_mount || !a_sd_ck_rw) {
    return false;
  }
  File sd_file_tmp = SD.open("/test.txt", FILE_WRITE); // テスト用ファイル
  delay(1);                                            // SPIの安定待ち(検証用)
  if (!sd_file_tmp) {
    Serial.println("Could not open SD test.txt file.");
    return false;
  }
  Serial.print("Checking SD card r/w... ");
  // 書き込みテスト用に4桁の乱数を作る
  randomSeed(long(analogRead(A0))); // 未接続ピンのノイズを種にする
  int rand_num_tmp = random(1000, 9999);

  Serial.print("write code ");
  Serial.print(rand_num_tmp);
  // ファイルに書き込む
  sd_file_tmp.println(rand_num_tmp);
  delayMicroseconds(1); // SPIの安定待ち(検証用)
  sd_file_tmp.close();
  delayMicroseconds(10); // SPIの安定待ち(検証用)
  // ファイルから読み込む
  String read_tmp;
  sd_file_tmp = SD.open("/test.txt");
  if (sd_file_tmp) {
    Serial.print(" and read code ");
    while (sd_file_tmp.available()) {
      const char c = char(sd_file_tmp.read());
      Serial.write(c);
      read_tmp += c;
    }
    sd_file_tmp.close();
  }
  SD.remove("/test.txt");
  delay(10);
  read_tmp.trim();
  const bool ok_tmp = (read_tmp == String(rand_num_tmp));
  if (!ok_tmp) {
    Serial.println("ERROR: SD card r/w check failed (read code differs).");
  }
  return ok_tmp;
}

//------------------------------------------------------------------------------------
//  各種オペレーション
//------------------------------------------------------------------------------------

#endif // __MERIDIAN_SD_H__
