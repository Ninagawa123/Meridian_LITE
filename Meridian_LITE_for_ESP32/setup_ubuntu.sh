#!/usr/bin/env bash
# Meridian_LITE セットアップ（Ubuntu 22.04 / 24.04 用）
#
#  使い方: ターミナルで  bash setup_ubuntu.sh
#  - 何をするかをチェックリストで選び、大事なところでは確認のダイアログを出します
#  - 済んでいる作業は「済」と表示され、最初からチェックが外れています（何度実行しても安全）
#  - 管理者権限が必要な作業はまとめて 1 回だけパスワードを聞きます（pkexec）
#  - ログ: このファイルと同じフォルダの setup_ubuntu.log

set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT="$SCRIPT_DIR/Meridian_LITE_for_ESP32"
HELPER="$PROJECT/tools/editor_helper.py"
PIO_HOME="${PLATFORMIO_CORE_DIR:-$HOME/.platformio}"
PIO_PY="$PIO_HOME/penv/bin/python"
PIO_BIN="$PIO_HOME/penv/bin/pio"
DESKTOP_FILE="$HOME/.local/share/applications/meridian-editor-helper.desktop"
LOG="$SCRIPT_DIR/setup_ubuntu.log"
UDEV_URL="https://raw.githubusercontent.com/platformio/platformio-core/develop/platformio/assets/system/99-platformio-udev.rules"
UDEV_DST="/etc/udev/rules.d/99-platformio-udev.rules"
INSTALLER_URL="https://raw.githubusercontent.com/platformio/platformio-core-installer/master/get-platformio.py"
UDP_PORT=22222
TITLE="Meridian_LITE セットアップ"

# ---- 端末で動かす（ダブルクリックで起動されたときは端末を開き直す） ----
# The new terminal does not start in this folder, so the script is given with its absolute path
if [ ! -t 1 ] && command -v gnome-terminal >/dev/null 2>&1; then
    exec gnome-terminal -- bash -c 'bash "$0"; echo; read -rp "Enter キーで閉じます"' "$SCRIPT_DIR/$(basename "${BASH_SOURCE[0]}")"
fi

if [ "$(id -u)" -eq 0 ]; then
    echo "sudo を付けずに、普通のユーザーで実行してください（必要なときだけパスワードを聞きます）。"
    exit 1
fi
if ! command -v zenity >/dev/null 2>&1; then
    echo "ダイアログ用の zenity がありません。先に次を実行してください:  sudo apt install zenity"
    exit 1
fi

TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT
RESULTS=()

# ---- 小さな道具 ----
log()  { printf '%s %s\n' "$(date '+%F %T')" "$*" | tee -a "$LOG"; }
esc()  { local s="$1"; s="${s//&/&amp;}"; s="${s//</&lt;}"; s="${s//>/&gt;}"; printf '%s' "$s"; }
ask()  { zenity --question --title="$TITLE" --width=520 --ok-label="${2:-実行する}" --cancel-label="${3:-やめる}" --text="$1" 2>/dev/null; }
info() { zenity --info --title="$TITLE" --width=520 --text="$1" 2>/dev/null; }
warn() { zenity --warning --title="$TITLE" --width=520 --text="$1" 2>/dev/null; }
result() { RESULTS+=("$1"); log "$1"; }

# コマンドを実行し、その間「処理中」の進捗バーと経過時間のダイアログを出す。出力は端末とログの両方へ
run_progress() {
    local text="$1"; shift
    log "RUN: $*"
    ( "$@" 2>&1 | tee -a "$LOG"; echo "${PIPESTATUS[0]}" >"$TMP/rc" ) &
    local pid=$! start=$SECONDS
    ( while kill -0 "$pid" 2>/dev/null; do
          e=$((SECONDS - start))
          printf '# %s\\n経過 %02d:%02d（完了率は取得できません）\n' "$text" $((e / 60)) $((e % 60))
          sleep 1
      done; echo 100 ) |
        zenity --progress --pulsate --auto-close --no-cancel --title="$TITLE" --width=520 --text="$text" 2>/dev/null
    wait "$pid"
    return "$(cat "$TMP/rc" 2>/dev/null || echo 1)"
}

# 時間のかかる調べものの間だけ「処理中」のダイアログを出す（busy_start 文言 → busy_stop）
busy_start() {
    ( while :; do echo "# $1"; sleep 1; done ) |
        zenity --progress --pulsate --no-cancel --title="$TITLE" --width=520 --text="$1" 2>/dev/null &
    BUSY_PID=$!
}
busy_stop() { kill "$BUSY_PID" 2>/dev/null; wait "$BUSY_PID" 2>/dev/null; }

# ---- いまの状態を調べる ----
is_ubuntu=0; grep -qi '^ID=ubuntu' /etc/os-release 2>/dev/null && is_ubuntu=1
has_code=0;   command -v code >/dev/null 2>&1 && has_code=1
chrome_cmd="$(command -v google-chrome || command -v google-chrome-stable || command -v microsoft-edge || true)"

done_venv()    { dpkg -s python3-venv >/dev/null 2>&1; }
done_dialout() { id -nG "$USER" | tr ' ' '\n' | grep -qx dialout; }
has_brltty()   { dpkg -s brltty >/dev/null 2>&1; }
done_udev()    { [ -f "$UDEV_DST" ]; }
done_ext()     { [ "$has_code" -eq 1 ] && code --list-extensions 2>/dev/null | grep -qix platformio.platformio-ide; }
done_core()    { [ -x "$PIO_PY" ] && [ -x "$PIO_BIN" ]; }
done_pkgs()    { compgen -G "$PIO_HOME/platforms/espressif32*" >/dev/null && [ -d "$PROJECT/.pio/libdeps" ]; }
done_register(){ [ -f "$DESKTOP_FILE" ] && grep -qF "$HELPER" "$DESKTOP_FILE"; }
ufw_enabled()  { grep -qi '^ENABLED=yes' /etc/ufw/ufw.conf 2>/dev/null; }
done_browser() { xdg-settings get default-web-browser 2>/dev/null | grep -qiE 'google-chrome|microsoft-edge'; }

if [ ! -f "$PROJECT/platformio.ini" ] || [ ! -f "$HELPER" ]; then
    warn "Meridian_LITE_for_ESP32 フォルダが見つかりません。\n\nこのスクリプトは meridian_config_editor.html と同じフォルダに置いて実行してください。\n\n探した場所: $(esc "$PROJECT")"
    exit 1
fi

log "===== セットアップ開始 ($(. /etc/os-release; echo "$PRETTY_NAME")) ====="

# ---- 1. 必要なアプリの確認 ----
missing=""
[ "$is_ubuntu" -eq 1 ] || missing+="・Ubuntu 以外の OS です。動くかもしれませんが、確認していません\n"
[ "$has_code" -eq 1 ]  || missing+="・VS Code がありません → https://code.visualstudio.com/ から .deb を入れてください\n"
[ -n "$chrome_cmd" ]   || missing+="・Google Chrome（または Edge）がありません → https://www.google.com/chrome/ から .deb を入れてください\n  （Firefox と Snap 版 Chromium では、エディタの保存と USB 書き込みが動きません）\n"
if [ -n "$missing" ]; then
    ask "次のものが足りません。\n\n$missing\nこのまま続けますか？（足りないものに関係する作業は飛ばします）" "続ける" "やめる" || exit 0
fi

# ---- 2. やることを選ぶ ----
row() { # id 内容 済んでいるか(0/1) [既定でチェックするか]
    local check="TRUE" state="未"
    if [ "$3" -eq 1 ]; then check="FALSE"; state="済"; fi
    [ "${4:-1}" -eq 0 ] && check="FALSE"
    ROWS+=("$check" "$1" "$2" "$state")
}
st() { "$@" && echo 1 || echo 0; }

busy_start "いまの状態を調べています…"
ROWS=()
row venv    "python3-venv を入れる（PlatformIO に必要）【管理者】"           "$(st done_venv)"
row dialout  "dialout グループに入る（USB シリアルの権限）【管理者】"         "$(st done_dialout)"
has_brltty && row brltty "brltty を外す（ESP32 の USB を横取りすることがある）【管理者】" 0 0
row udev     "PlatformIO の udev ルールを入れる【管理者】"                    "$(st done_udev)"
ufw_enabled && row ufw "ファイアウォールで UDP ${UDP_PORT} を許可（コンソール用）【管理者】" 0
if [ "$has_code" -eq 1 ]; then
    row ext  "VS Code に PlatformIO IDE 拡張を入れる"                         "$(st done_ext)"
fi
row core     "PlatformIO Core を入れる（~/.platformio）"                      "$(st done_core)"
row pkgs     "ESP32 のツールとライブラリを先にダウンロード（数分〜十数分）"   "$(st done_pkgs)"
row register "meridian-helper:// を登録（HTML を直接開いても動くように）"     "$(st done_register)"
[ -n "$chrome_cmd" ] && row browser "既定のブラウザを Chrome にする"           "$(st done_browser)"
[ "$has_code" -eq 1 ] && row vscode "最後に VS Code でプロジェクトを開く"     0
busy_stop

CHOICE="$(zenity --list --checklist --title="$TITLE" --width=760 --height=520 \
    --text="実行する作業にチェックを入れてください。「済」は終わっている作業です。\n【管理者】の作業は、あとでまとめて 1 回だけパスワードを聞きます。" \
    --column="実行" --column="id" --column="作業" --column="状態" --hide-column=2 --print-column=2 --separator=" " \
    "${ROWS[@]}" 2>/dev/null)" || { log "キャンセルされました"; exit 0; }
want() { [[ " $CHOICE " == *" $1 "* ]]; }
log "選択: $CHOICE"

# ---- 3. 管理者の作業（まとめて 1 回） ----
ROOT_SH="$TMP/root.sh"
ROOT_LIST=""
printf 'set -u\nfail=0\nstep() { echo "== $1"; shift; "$@" || { echo "!! 失敗: $*"; fail=1; }; }\n' >"$ROOT_SH"

if want venv; then
    echo 'step "python3-venv" bash -c "apt-get update && apt-get install -y python3-venv"' >>"$ROOT_SH"
    ROOT_LIST+="・apt で python3-venv を入れる\n"
fi
if want dialout; then
    printf 'step "dialout" usermod -aG dialout %q\n' "$USER" >>"$ROOT_SH"
    ROOT_LIST+="・ユーザー $USER を dialout グループに入れる\n"
fi
if want brltty; then
    if ask "brltty は点字ディスプレイ用のソフトです。\n点字ディスプレイを使っていなければ、外しても困りません。\n\n外しますか？" "外す" "外さない"; then
        echo 'step "brltty" apt-get remove -y brltty' >>"$ROOT_SH"
        ROOT_LIST+="・apt で brltty を外す\n"
    else
        result "－ brltty: 外さないことにしました"
    fi
fi
if want udev; then
    if curl -fsSL "$UDEV_URL" -o "$TMP/udev.rules" 2>>"$LOG" && grep -q 'ATTRS{idVendor}' "$TMP/udev.rules"; then
        if zenity --text-info --title="udev ルールの中身（$UDEV_DST に入れます）" --width=820 --height=560 \
            --filename="$TMP/udev.rules" --ok-label="この内容で入れる" --cancel-label="入れない" 2>/dev/null; then
            chmod 644 "$TMP/udev.rules"
            printf 'step "udev" install -m 0644 %q %q\n' "$TMP/udev.rules" "$UDEV_DST" >>"$ROOT_SH"
            echo 'step "udev reload" udevadm control --reload-rules' >>"$ROOT_SH"
            echo 'step "udev trigger" udevadm trigger' >>"$ROOT_SH"
            ROOT_LIST+="・udev ルールを $UDEV_DST に入れて読み込み直す\n"
        else
            result "－ udev ルール: 入れないことにしました"
        fi
    else
        result "✗ udev ルール: ダウンロードできませんでした（インターネット接続を確認）"
    fi
fi
if want ufw; then
    printf 'step "ufw" ufw allow %d/udp comment "Meridian console"\n' "$UDP_PORT" >>"$ROOT_SH"
    ROOT_LIST+="・ファイアウォール（ufw）で UDP $UDP_PORT の受信を許可する\n"
fi
echo 'exit $fail' >>"$ROOT_SH"

if [ -n "$ROOT_LIST" ]; then
    if ask "次の作業を管理者権限で実行します。\n\n$ROOT_LIST\nこのあとパスワードを聞かれます。実行しますか？"; then
        if command -v pkexec >/dev/null 2>&1 && [ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]; then
            run_progress "管理者の作業を実行しています…（パスワードの画面が出たら入力してください）" pkexec bash "$ROOT_SH"
        else
            echo "管理者パスワードを入力してください:"
            sudo -v
            run_progress "管理者の作業を実行しています…" sudo bash "$ROOT_SH"
        fi
        if [ $? -eq 0 ]; then
            result "✔ 管理者の作業: すべて成功"
        else
            result "✗ 管理者の作業: 一部失敗（ログ $LOG を確認）"
        fi
    else
        result "－ 管理者の作業: 実行しませんでした"
    fi
fi

# ---- 4. ユーザーの作業 ----
if want ext; then
    if run_progress "VS Code に PlatformIO IDE 拡張を入れています…" code --install-extension platformio.platformio-ide; then
        result "✔ PlatformIO IDE 拡張"
    else
        result "✗ PlatformIO IDE 拡張: 失敗"
    fi
fi

if want core; then
    if ! done_venv; then
        result "✗ PlatformIO Core: python3-venv がないので飛ばしました"
    elif ask "PlatformIO の公式インストーラをダウンロードして実行します。\n\n$INSTALLER_URL\n\n入れる場所: $(esc "$PIO_HOME")\n（VS Code の拡張が初回に自動でやることと同じです）"; then
        if curl -fsSL "$INSTALLER_URL" -o "$TMP/get-platformio.py" 2>>"$LOG" &&
            run_progress "PlatformIO Core を入れています…" python3 "$TMP/get-platformio.py"; then
            result "✔ PlatformIO Core"
        else
            result "✗ PlatformIO Core: 失敗（ログを確認）"
        fi
    else
        result "－ PlatformIO Core: 実行しませんでした"
    fi
fi

if want pkgs; then
    if ! done_core; then
        result "✗ ESP32 ツールのダウンロード: PlatformIO Core がないので飛ばしました"
    elif ask "platformio.ini に書かれた ESP32 用のツールとライブラリをダウンロードします。\n（数百 MB、数分〜十数分かかります。ビルドや書き込みはしません）"; then
        if run_progress "ESP32 用のツールとライブラリをダウンロードしています…（初回は時間がかかります）" \
            "$PIO_BIN" pkg install -d "$PROJECT"; then
            result "✔ ESP32 ツールとライブラリ"
        else
            result "✗ ESP32 ツールのダウンロード: 失敗（ログを確認）"
        fi
    else
        result "－ ESP32 ツールのダウンロード: 実行しませんでした"
    fi
fi

if want register; then
    if ! done_core; then
        result "✗ meridian-helper:// の登録: PlatformIO Core がないので飛ばしました（Build が動かなくなるため）"
    elif run_progress "meridian-helper:// を登録しています…" "$PIO_PY" "$HELPER" --register; then
        result "✔ meridian-helper:// を登録（フォルダを移動したら登録し直してください）"
    else
        result "✗ meridian-helper:// の登録: 失敗"
    fi
fi

if want browser; then
    if ask "既定のブラウザを Google Chrome に変えます。\n（PlatformIO の Open Config Editor などは既定のブラウザで開きます）" "変える" "変えない"; then
        if xdg-settings set default-web-browser google-chrome.desktop 2>>"$LOG"; then
            result "✔ 既定のブラウザ: Google Chrome"
        else
            result "✗ 既定のブラウザ: 変更に失敗（設定 → 既定のアプリケーション で変えてください）"
        fi
    else
        result "－ 既定のブラウザ: 変えませんでした"
    fi
fi

# ---- 5. まとめ ----
NOTES=""
if want dialout && id -nG "$USER" | tr ' ' '\n' | grep -qx dialout && ! id -nG | tr ' ' '\n' | grep -qx dialout; then
    NOTES+="・dialout グループは、一度ログアウトしてログインし直すと有効になります。\n"
fi
want udev && NOTES+="・ESP32 をつないでいたら、USB を一度抜いて挿し直してください。\n"
[ ${#RESULTS[@]} -eq 0 ] && RESULTS+=("（実行した作業はありません）")
SUMMARY="$(printf '%s\n' "${RESULTS[@]}")"
info "$(esc "$SUMMARY")\n\n$NOTES\nログ: $(esc "$LOG")"

if want vscode; then
    code "$PROJECT" >/dev/null 2>&1 &
    info "VS Code で Meridian_LITE_for_ESP32 を開きました。続けて画面で次を行ってください。\n\n1. 上に「Restricted Mode」と出たら、それを押して「Trust」（信頼する）を選ぶ\n2. 左端のアリのアイコン → Project Tasks の読み込みが終わるのを待つ\n3. esp32dev → Custom → Open Config Editor（または Open Console）"
fi

log "===== セットアップ終了 ====="
