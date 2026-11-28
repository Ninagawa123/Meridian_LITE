#ifndef __MERIDIAN_EEPROM_H__
#define __MERIDIAN_EEPROM_H__

// ヘッダファイルの読み込み
#include "config.h"
#include "main.h"
#include "mrd_servo.h" // mrd_servo_retrim
#include "mrd_util.h"

// ライブラリ導入
#include <EEPROM.h>

// EEPROMのページ. 1ページ = Meridim90 1つ分(90語 = 180バイト). P0-P15 の16ページ(docs/EEPROM_LAYOUT.md).
// 語[0]はページの印(MRD_EEP_MARK + p), 語[1]は配置の版, 語[2]-[87]はデータ, 語[88]は0, 語[89]はチェックサム(mrd.cksm_val).
// 通信(10200+p / 10300+p)で読み書きするのはデータの語[2]-[87]だけ. 印・版・チェックサムはボードが書くときに付ける.
#define MRD_EEP_PAGES      16     // ページ数(10200+p / 10300+p の p は 0-15)
#define MRD_EEP_PAGE_WORDS 90     // 1ページの語数
#define MRD_EEP_PAGE_BYTES 180    // 1ページのバイト数
#define MRD_EEP_DATA_FIRST 2      // 通信で読み書きするデータの最初の語
#define MRD_EEP_DATA_LAST  87     // 通信で読み書きするデータの最後の語
#define MRD_EEP_MARK       0x4D00 // 語[0]: "M" + ページ番号
// 語[1]に入れる P0-P11 の配置の版(P12以降は1). Meridian_console_lite.html の MRD_EEP_VERSIONS と同じ
const int16_t MRD_EEP_VERSIONS[12] = {3, 2, 1, 1, 4, 2, 2, 2, 2, 1, 1, 1};

// 起動時の書き込み(EEPROM_SET)と 10101 で扱うP0-P2の大きさ(バイト). short型で3*90個.
// 共用体はスタックに置くので16ページ分にはしない(スタックがあふれる). P3以降はページ単位で読み書きする
#define MRD_EEPROM_DATA_SIZE 540
static_assert(EEPROM_SIZE >= MRD_EEPROM_DATA_SIZE, "EEPROM_SIZE must be 540 or more");
static_assert(EEPROM_SIZE % MRD_EEP_PAGE_BYTES == 0, "EEPROM_SIZE must be a multiple of 180 (one page)");

// EEPROM読み書き用共用体(P0-P2)
typedef union {
  uint8_t bval[MRD_EEPROM_DATA_SIZE]; // 1バイト単位で540個のデータを持つ
  int16_t saval[3][90];               // short型で3*90個の配列データを持つ
  uint16_t usaval[3][90];             // unsigned short型で3*90個の配列データを持つ
  int16_t sval[270];                  // short型で270個のデータを持つ
  uint16_t usval[270];                // unsigned short型で270個のデータを持つ
} UnionEEPROM;

//==================================================================================================
//  EEPROM関連の処理
//==================================================================================================

/// @brief EEPROMの初期化.
/// @param a_eeprom_size EEPROMのバイト長.
/// @return 初期化が成功すればtrue, 失敗ならfalseを返す.
bool mrd_eeprom_init(int a_eeprom_size) { return EEPROM.begin(a_eeprom_size); }

/// @brief サーボ設定構造体からEEPROMに書く配列データを作る. P1にサーボの設定を入れ, P0とP2のデータは0.
/// @param a_sv サーボ設定を保持する構造体.
/// @return EEPROMに書く配列データ(UnionEEPROM型).
UnionEEPROM mrd_eeprom_make_data_from_cfg(const ServoParam &a_sv) {
  UnionEEPROM array_tmp = {0};
  for (int i = 0; i < MRD_SERVO_SLOTS; i++) {
    // 設定ワード. bit0: マウント, bit1-7: サーボID, bit8: 回転方向(1:正転)
    const uint16_t l_tmp = (a_sv.m_ixl_mount[i] ? 0x0001 : 0) | uint16_t((a_sv.m_ixl_id[i] & 0x7F) << 1) |
                           (a_sv.m_ixl_cw[i] > 0 ? 0x0100 : 0);
    const uint16_t r_tmp = (a_sv.m_ixr_mount[i] ? 0x0001 : 0) | uint16_t((a_sv.m_ixr_id[i] & 0x7F) << 1) |
                           (a_sv.m_ixr_cw[i] > 0 ? 0x0100 : 0);
    array_tmp.saval[1][MRD_L_ORIGIDX + i * 2] = l_tmp;
    array_tmp.saval[1][MRD_R_ORIGIDX + i * 2] = r_tmp;
    // 各サーボの直立デフォルト角度(トリム). degreeを100倍したshortで入れる
    array_tmp.saval[1][MRD_L_ORIGIDX + 1 + i * 2] = mrd.float2HfShort(a_sv.m_ixl_trim[i]);
    array_tmp.saval[1][MRD_R_ORIGIDX + 1 + i * 2] = mrd.float2HfShort(a_sv.m_ixr_trim[i]);
  }
  return array_tmp;
}

/// @brief EEPROMのP0-P2を読み込んで返す.
/// @return UnionEEPROM のフォーマットで配列を返す.
UnionEEPROM mrd_eeprom_read() {
  UnionEEPROM read_data_tmp = {0};
  for (int i = 0; i < MRD_EEPROM_DATA_SIZE; i++) { // 1バイトずつ読む
    read_data_tmp.bval[i] = EEPROM.read(i);
  }
  return read_data_tmp;
}

/// @brief ページの印・版・チェックサムを付ける(Meridian_console_lite.html の eep_seal と同じ).
/// @param a_page ページ番号.
/// @param a_words ページの90語. 語[0], [1], [88], [89] を書き換える.
void mrd_eeprom_page_seal(int a_page, int16_t *a_words) {
  a_words[0] = int16_t(MRD_EEP_MARK + a_page);
  a_words[1] = (a_page < int(sizeof(MRD_EEP_VERSIONS) / sizeof(MRD_EEP_VERSIONS[0]))) ? MRD_EEP_VERSIONS[a_page] : 1;
  a_words[MRD_EEP_PAGE_WORDS - 2] = 0;
  a_words[MRD_EEP_PAGE_WORDS - 1] = mrd.cksm_val(a_words, MRD_EEP_PAGE_WORDS);
}

/// @brief ページに印とチェックサムが付いているか(ボードかコンソールが書いたページか).
/// @param a_page ページ番号.
/// @param a_words ページの90語.
/// @return 付いていればtrue.
bool mrd_eeprom_page_valid(int a_page, int16_t *a_words) {
  return a_words[0] == int16_t(MRD_EEP_MARK + a_page) && mrd.cksm_rslt(a_words, MRD_EEP_PAGE_WORDS);
}

/// @brief EEPROMで使えるページ数(EEPROM_SIZE と EEPROM.begin() の結果で決まる. 最大 MRD_EEP_PAGES).
int mrd_eeprom_pages() { return min(int(MRD_EEP_PAGES), int(EEPROM.length() / MRD_EEP_PAGE_BYTES)); }

/// @brief EEPROMの1ページ(90語)を読む.
/// @param a_page ページ番号(0 から mrd_eeprom_pages()-1).
/// @param a_words 読み込み先(90語).
/// @return ページが範囲内で読めた場合はtrue.
bool mrd_eeprom_read_page(int a_page, int16_t *a_words) {
  if (a_page < 0 || a_page >= mrd_eeprom_pages()) {
    return false;
  }
  uint8_t *bytes_tmp = reinterpret_cast<uint8_t *>(a_words);
  for (int i = 0; i < MRD_EEP_PAGE_BYTES; i++) {
    bytes_tmp[i] = EEPROM.read(a_page * MRD_EEP_PAGE_BYTES + i);
  }
  return true;
}

/// @brief EEPROMの書き込みが禁止されているか(config.h の EEPROM_PROTECT). 禁止ならメッセージを出す.
/// @param a_serial 出力先シリアルの指定.
/// @return 禁止ならtrue.
bool mrd_eeprom_protected(HardwareSerial &a_serial) {
  if (flg.m_eeprom_protect) {
    a_serial.println("EEPROM is protected. To unprotect, please set 'EEPROM_PROTECT' to 0.");
  }
  return flg.m_eeprom_protect;
}

/// @brief EEPROMの1ページに, Meridimのデータの語[2]-[87]を書く(10300+p, 10101).
///        印・版・チェックサムを付け, 内容が違うバイトだけを書いてcommitする.
/// @param a_page ページ番号(0 から mrd_eeprom_pages()-1).
/// @param a_meridim_words Meridimの90語(語[2]-[87]だけを使う).
/// @param a_serial 出力先シリアルの指定.
/// @return 書けた(またはすでに同じ内容だった)場合はtrue. 書き込み禁止, 範囲外, commitの失敗はfalse.
bool mrd_eeprom_write_page(int a_page, const int16_t *a_meridim_words, HardwareSerial &a_serial) {
  if (mrd_eeprom_protected(a_serial)) {
    return false;
  }
  if (a_page < 0 || a_page >= mrd_eeprom_pages()) {
    a_serial.println("Error: EEPROM page out of range (EEPROM_SIZE).");
    return false;
  }
  int16_t words_tmp[MRD_EEP_PAGE_WORDS] = {0};
  memcpy(&words_tmp[MRD_EEP_DATA_FIRST], &a_meridim_words[MRD_EEP_DATA_FIRST],
         sizeof(int16_t) * (MRD_EEP_DATA_LAST - MRD_EEP_DATA_FIRST + 1));
  mrd_eeprom_page_seal(a_page, words_tmp);

  const uint8_t *bytes_tmp = reinterpret_cast<const uint8_t *>(words_tmp);
  bool renew_tmp = false;
  for (int i = 0; i < MRD_EEP_PAGE_BYTES; i++) {
    const int addr_tmp = a_page * MRD_EEP_PAGE_BYTES + i;
    if (EEPROM.read(addr_tmp) != bytes_tmp[i]) {
      EEPROM.write(addr_tmp, bytes_tmp[i]);
      renew_tmp = true;
    }
  }
  if (renew_tmp && !EEPROM.commit()) {
    a_serial.println("Error: EEPROM commit failed.");
    return false;
  }
  return true;
}

/// @brief EEPROMの1ページのデータの語[2]-[87]をMeridimに入れ, [0]を 10200+p にする(10200+p の返信).
///        ほかの語([1]連番, [88]エラー, [89]チェックサム)は送信時に作られる.
/// @param a_page ページ番号.
/// @param a_meridim 書き込み先のMeridim配列.
/// @return ページが範囲内で読めた場合はtrue.
bool mrd_eeprom_page_to_meridim(int a_page, Meridim90Union &a_meridim) {
  int16_t words_tmp[MRD_EEP_PAGE_WORDS];
  if (!mrd_eeprom_read_page(a_page, words_tmp)) {
    return false;
  }
  memcpy(&a_meridim.sval[MRD_EEP_DATA_FIRST], &words_tmp[MRD_EEP_DATA_FIRST],
         sizeof(int16_t) * (MRD_EEP_DATA_LAST - MRD_EEP_DATA_FIRST + 1));
  a_meridim.sval[MRD_MASTER] = MCMD_EEPROM_BOARDTOPC_DATA0 + a_page;
  return true;
}

// stg はサーボ設定(setting)の略. P1の90語で, スロットごとに設定ワード(マウント, ID, 回転方向)とトリムが並ぶ.

/// @brief サーボ設定の90語に, サーボの設定が書かれているか.
///        並びはEEPROMの[1][*]と同じで, [20+i*2]が設定ワード, [21+i*2]がトリム. R系統は[50]から.
/// @param a_words サーボ設定の90語.
/// @param a_num 調べるスロット数.
/// @return 書かれていればtrue. 未書き込み(マウントが1つもない)や消去状態(すべて0xFFFF)ならfalse.
bool mrd_eeprom_servo_stg_valid(const int16_t *a_words, int a_num) {
  bool mounted_tmp = false;
  bool erased_tmp = true;
  for (int i = 0; i < a_num; i++) {
    const uint16_t l_tmp = uint16_t(a_words[MRD_L_ORIGIDX + i * 2]);
    const uint16_t r_tmp = uint16_t(a_words[MRD_R_ORIGIDX + i * 2]);
    mounted_tmp = mounted_tmp || (l_tmp & 0x0001) || (r_tmp & 0x0001);
    erased_tmp = erased_tmp && l_tmp == 0xFFFF && r_tmp == 0xFFFF;
  }
  return mounted_tmp && !erased_tmp;
}

/// @brief サーボ設定の90語(EEPROMの[1][*]と同じ並び)の, トリムと回転方向だけをサーボ値構造体に反映する.
///        いまの姿勢が変わらないように目標値などを換算する(mrd_servo_retrim). マウントとIDは変えない.
/// @param a_sv サーボ設定を保持する構造体.
/// @param a_words サーボ設定の90語.
void mrd_eeprom_servo_trims_apply(ServoParam &a_sv, const int16_t *a_words) {
  for (int i = 0; i < a_sv.m_num_max; i++) {
    mrd_servo_retrim(a_sv, L, i, a_words[MRD_L_ORIGIDX + 1 + i * 2] / 100.0f, (uint16_t(a_words[MRD_L_ORIGIDX + i * 2]) & 0x0100) ? 1 : -1);
    mrd_servo_retrim(a_sv, R, i, a_words[MRD_R_ORIGIDX + 1 + i * 2] / 100.0f, (uint16_t(a_words[MRD_R_ORIGIDX + i * 2]) & 0x0100) ? 1 : -1);
  }
}

/// @brief サーボ設定の90語(EEPROMの[1][*]と同じ並び)をサーボ値構造体に反映する.
/// @param a_sv サーボ設定を保持する構造体.
/// @param a_words サーボ設定の90語.
/// @param a_keep_pose true は動作中の読み込み用. トリムと回転方向だけを, いまの姿勢を保って反映する
///        (mrd_eeprom_servo_trims_apply). マウントとIDは次の起動から反映. false は起動時用で, すべて入れる.
///        マウントは config.h の IXL_MT/IXR_MT でUARTのサーボにしたスロットだけ有効. この語では外すことだけできる.
void mrd_eeprom_servo_stg_apply(ServoParam &a_sv, const int16_t *a_words, bool a_keep_pose) {
  if (a_keep_pose) {
    mrd_eeprom_servo_trims_apply(a_sv, a_words);
    return;
  }
  for (UartLine line_tmp : {L, R}) { // P1の並びはMeridimと同じ(L系統は[20]から, R系統は[50]から)
    const MrdSvLine ln = mrd_sv_line(a_sv, line_tmp);
    for (int i = 0; i < a_sv.m_num_max; i++) {
      const uint16_t word_tmp = uint16_t(a_words[ln.m_orig + i * 2]);
      // 各サーボのマウント有無(bit0)
      ln.m_mount[i] = (word_tmp & 0x0001) && ln.m_mt[i] != NOSERVO && !mrd_servo_is_pwm_type(ln.m_mt[i]);
      ln.m_id[i] = (word_tmp >> 1) & 0x007F; // 各サーボの実サーボ呼び出しID番号(bit1-7)
      // 各サーボの回転方向(bit8)と直立デフォルト角度(トリム). トリムはdegreeを100倍した値で入っている
      ln.m_cw[i] = ((word_tmp >> 8) & 0x0001) ? 1 : -1;
      ln.m_trim[i] = a_words[ln.m_orig + 1 + i * 2] / 100.0f;
    }
  }
}

/// @brief サーボ設定の90語(EEPROMの[1][*]と同じ並び)を, スロットごとに1行ずつシリアルに表示する.
/// @param a_words サーボ設定の90語.
/// @param a_num 表示するスロット数.
/// @param a_serial 出力先シリアルの指定.
void mrd_eeprom_servo_stg_print(const int16_t *a_words, int a_num, HardwareSerial &a_serial) {
  for (int i = 0; i < a_num; i++) {
    const uint16_t l_tmp = uint16_t(a_words[MRD_L_ORIGIDX + i * 2]);
    const uint16_t r_tmp = uint16_t(a_words[MRD_R_ORIGIDX + i * 2]);
    a_serial.printf("L-idx:%2d, id:%2d, mt:%d, cw:%+d, trm:%+7.2f  R-idx:%2d, id:%2d, mt:%d, cw:%+d, trm:%+7.2f\n", i,
                    (l_tmp >> 1) & 0x7F, l_tmp & 1, (l_tmp & 0x0100) ? 1 : -1, a_words[MRD_L_ORIGIDX + 1 + i * 2] / 100.0f, i,
                    (r_tmp >> 1) & 0x7F, r_tmp & 1, (r_tmp & 0x0100) ? 1 : -1, a_words[MRD_R_ORIGIDX + 1 + i * 2] / 100.0f);
  }
}

/// @brief EEPROMのP1(サーボ設定)を読み込みサーボ値構造体に反映する.
///        EEPROMにサーボの設定が書かれていなければ(未書き込み, 消去状態)反映せず, いまの値のままにする.
/// @param a_sv サーボ設定を保持する構造体.
/// @param a_keep_pose いまの姿勢を保つか(mrd_eeprom_servo_stg_apply).
/// @param a_monitor シリアルモニタへのデータ表示.
/// @param a_serial 出力先シリアルの指定.
/// @return 反映した場合はtrue, EEPROMにサーボの設定がなければfalseを返す.
bool mrd_eeprom_servo_stg_load(ServoParam &a_sv, bool a_keep_pose, bool a_monitor, HardwareSerial &a_serial) {
  int16_t words_tmp[MRD_EEP_PAGE_WORDS];
  if (!mrd_eeprom_read_page(1, words_tmp) || !mrd_eeprom_servo_stg_valid(words_tmp, a_sv.m_num_max)) {
    a_serial.println("No servo settings in EEPROM. Keep the current servo settings.");
    return false;
  }
  a_serial.println("Load and set servo settings from EEPROM.");
  mrd_eeprom_servo_stg_apply(a_sv, words_tmp, a_keep_pose);
  if (a_monitor) {
    mrd_eeprom_servo_stg_print(words_tmp, a_sv.m_num_max, a_serial);
  }
  return true;
}

/// @brief EEPROMのP0-P2の内容をシリアルにダンプ出力する.
/// @param a_bhd ダンプの表示形式(0:Bin, 1:Hex, 2:Dec).
/// @param a_serial 出力先シリアルの指定.
void mrd_eeprom_dump_to_serial(int a_bhd, HardwareSerial &a_serial) {
  const UnionEEPROM data_tmp = mrd_eeprom_read();
  const int base_tmp = (a_bhd == Bin) ? BIN : (a_bhd == Hex) ? HEX : DEC;
  a_serial.printf("EEPROM Length %d byte, 16bit Dump;\n", int(EEPROM.length()));
  for (int i = 0; i < 270; i++) {
    a_serial.print(data_tmp.sval[i], base_tmp);
    a_serial.print((i % 90 == 89) ? "\n" : "/"); // 1ページ(90語)ごとに改行
  }
}

/// @brief EEPROMの各ページに印とチェックサムが付いているかを1行で表示する(CHECK_EEPROM_RW).
/// @param a_serial 出力先シリアルの指定.
void mrd_eeprom_ck_pages(HardwareSerial &a_serial) {
  a_serial.print("EEPROM pages with mark and checksum:");
  for (int p = 0; p < mrd_eeprom_pages(); p++) {
    int16_t words_tmp[MRD_EEP_PAGE_WORDS];
    if (mrd_eeprom_read_page(p, words_tmp) && mrd_eeprom_page_valid(p, words_tmp)) {
      a_serial.printf(" P%d", p);
    }
  }
  a_serial.println();
}

/// @brief EEPROMのP0-P2に配列データを書き込む(起動時の EEPROM_SET). 各ページに印・版・チェックサムを付ける.
/// @param a_write_data EEPROM書き込み用の配列データ.
/// @param a_serial 出力先シリアルの指定.
/// @return 書き込んだ, またはすでに同じ値だった場合はtrueを, 書き込めなかった場合はfalseを返す.
bool mrd_eeprom_write(UnionEEPROM a_write_data, HardwareSerial &a_serial) {
  if (mrd_eeprom_protected(a_serial)) {
    return false;
  }
  if (EEPROM.length() < MRD_EEPROM_DATA_SIZE) {
    a_serial.println("Error: EEPROM address out of range.");
    return false;
  }
  for (int p = 0; p < MRD_EEPROM_DATA_SIZE / MRD_EEP_PAGE_BYTES; p++) {
    mrd_eeprom_page_seal(p, a_write_data.saval[p]);
  }
  bool renew_tmp = false; // 書き込みコミットを実施するか
  for (int i = 0; i < MRD_EEPROM_DATA_SIZE; i++) {
    if (EEPROM.read(i) != a_write_data.bval[i]) { // 内容が違うbyteだけを書く
      EEPROM.write(i, a_write_data.bval[i]);
      renew_tmp = true;
    }
  }
  mrd_eeprom_servo_stg_print(a_write_data.saval[1], MRD_SERVO_SLOTS, a_serial);
  if (!renew_tmp) {
    a_serial.println("Value not changed.(same value)");
    return true; // すでに同じ値なので書き込み済みとする
  }
  if (!EEPROM.commit()) { // 書き込みを確定する
    a_serial.println("Error: EEPROM commit failed.");
    return false;
  }
  a_serial.println("Value updated.");
  return true;
}

#endif // __MERIDIAN_EEPROM_H__
