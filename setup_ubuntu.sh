#!/usr/bin/env bash
# Meridian_LITE セットアップ（Ubuntu 22.04 / 24.04 用）
#
#  使い方: ターミナルで  bash setup_ubuntu.sh
#  - 最初に表示する言語（日本語 / English）を選びます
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
# Valkey of Meridian_console.py (same server: REDIS_PORT, _VALKEY_DEFAULT_KEYS)
VALKEY_PORT=6379
VALKEY_KEYS="merikey_psclon_sub merikey_psclon_pub"

# ---- 端末で動かす（ダブルクリックで起動されたときは端末を開き直す） ----
# The new terminal does not start in this folder, so the script is given with its absolute path
if [ ! -t 1 ] && command -v gnome-terminal >/dev/null 2>&1; then
    exec gnome-terminal -- bash -c 'bash "$0"; echo; read -rp "Enter キーで閉じます / Press Enter to close"' "$SCRIPT_DIR/$(basename "${BASH_SOURCE[0]}")"
fi

if [ "$(id -u)" -eq 0 ]; then
    echo "sudo を付けずに、普通のユーザーで実行してください（必要なときだけパスワードを聞きます）。"
    echo "Run this as a normal user, without sudo (the password is asked only when needed)."
    exit 1
fi
if ! command -v zenity >/dev/null 2>&1; then
    echo "ダイアログ用の zenity がありません。先に次を実行してください:  sudo apt install zenity"
    echo "zenity (used for the dialogs) is missing. Run this first:  sudo apt install zenity"
    exit 1
fi

# ---- 表示する言語 ----
# L "Japanese" "English" -> the text of the selected language
UI_LANG=en
L() { if [ "$UI_LANG" = ja ]; then printf '%s' "$1"; else printf '%s' "$2"; fi; }
# Ask for the language. The language of the OS is selected at first; Cancel ends the setup
lang_ja=FALSE; lang_en=TRUE
case "${LC_ALL:-${LC_MESSAGES:-${LANG:-}}}" in ja*) lang_ja=TRUE; lang_en=FALSE ;; esac
UI_LANG="$(zenity --list --radiolist --title="Meridian_LITE Setup" --width=420 --height=260 \
    --text="表示する言語を選んでください。\nSelect a language." \
    --column="" --column="id" --column="言語 / Language" --hide-column=2 --print-column=2 \
    "$lang_ja" ja "日本語" "$lang_en" en "English" 2>/dev/null)" || exit 0
[ -n "$UI_LANG" ] || exit 0
TITLE="$(L "Meridian_LITE セットアップ" "Meridian_LITE Setup")"

TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT
RESULTS=()

# ---- 小さな道具 ----
log()  { printf '%s %s\n' "$(date '+%F %T')" "$*" | tee -a "$LOG"; }
esc()  { local s="$1"; s="${s//&/&amp;}"; s="${s//</&lt;}"; s="${s//>/&gt;}"; printf '%s' "$s"; }
ask()  { zenity --question --title="$TITLE" --width=520 --ok-label="${2:-$(L "実行する" "Run")}" --cancel-label="${3:-$(L "やめる" "Cancel")}" --text="$1" 2>/dev/null; }
info() { zenity --info --title="$TITLE" --width=520 --text="$1" 2>/dev/null; }
warn() { zenity --warning --title="$TITLE" --width=520 --text="$1" 2>/dev/null; }
result() { RESULTS+=("$1"); log "$1"; }

# コマンドを実行し、その間「処理中」の進捗バーと経過時間のダイアログを出す。出力は端末とログの両方へ
run_progress() {
    local text="$1"; shift
    log "RUN: $*"
    ( "$@" 2>&1 | tee -a "$LOG"; echo "${PIPESTATUS[0]}" >"$TMP/rc" ) &
    local pid=$! start=$SECONDS elapsed
    elapsed="$(L '経過 %02d:%02d（完了率は取得できません）' 'Elapsed %02d:%02d (percentage not available)')"
    ( while kill -0 "$pid" 2>/dev/null; do
          e=$((SECONDS - start))
          printf "# %s\\\\n$elapsed\n" "$text" $((e / 60)) $((e % 60))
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

# ---- Valkey (for Meridian_console.py) ----
has_valkey()   { command -v valkey-server >/dev/null 2>&1; }
# apt has a valkey-server package (universe of Ubuntu 24.04 and later, not 22.04)
apt_valkey()   { apt-cache policy valkey-server 2>/dev/null | grep -q 'Candidate: [0-9]'; }
# A server answers on the Valkey port (same check as the status of Meridian_console.py)
valkey_up()    { (exec 3<>"/dev/tcp/127.0.0.1/$VALKEY_PORT") 2>/dev/null; }
# Start Valkey like the Start button of Meridian_console.py (no save file, in /tmp). It runs until shutdown or restart.
# Already running: not started again. Then creates the keys of the console (hash of 90 zeros) that do not exist yet
valkey_start() {
    local key i fields
    if valkey_up; then
        echo "$(L "Valkey はすでに動いています（ポート ${VALKEY_PORT}）" "Valkey is already running (port $VALKEY_PORT)")"
    else
        valkey-server --port "$VALKEY_PORT" --save "" --dir /tmp --dbfilename valkey_meridis.rdb --daemonize yes || return 1
        i=0
        until valkey_up; do
            i=$((i + 1))
            [ $i -ge 50 ] && { echo "$(L "Valkey が 5 秒たっても応答しません" "Valkey did not respond within 5 s")"; return 1; }
            sleep 0.1
        done
        echo "$(L "Valkey を起動しました（ポート ${VALKEY_PORT}）" "Valkey started (port $VALKEY_PORT)")"
    fi
    command -v valkey-cli >/dev/null 2>&1 || { echo "$(L "valkey-cli が見つからないので、キーを作れませんでした" "valkey-cli not found: the keys were not created")"; return 1; }
    fields=""
    for ((i = 0; i < 90; i++)); do fields+=" $i 0"; done
    for key in $VALKEY_KEYS; do
        if [ "$(valkey-cli -p "$VALKEY_PORT" exists "$key")" = "0" ]; then
            valkey-cli -p "$VALKEY_PORT" hset "$key" $fields >/dev/null || return 1
        fi
        echo "$(L "キーの準備ができました: $key" "Key ready: $key")"
    done
}

if [ ! -f "$PROJECT/platformio.ini" ] || [ ! -f "$HELPER" ]; then
    warn "$(L "Meridian_LITE_for_ESP32 フォルダが見つかりません。\n\nこのスクリプトは meridian_config_editor.html と同じフォルダに置いて実行してください。\n\n探した場所: $(esc "$PROJECT")" "The Meridian_LITE_for_ESP32 folder was not found.\n\nPut this script in the same folder as meridian_config_editor.html and run it there.\n\nSearched: $(esc "$PROJECT")")"
    exit 1
fi

log "===== $(L "セットアップ開始" "Setup started") ($(. /etc/os-release; echo "$PRETTY_NAME")) ====="

# ---- 1. 必要なアプリの確認 ----
missing=""
[ "$is_ubuntu" -eq 1 ] || missing+="$(L "・Ubuntu 以外の OS です。動くかもしれませんが、確認していません\n" "- This OS is not Ubuntu. The setup may work, but it has not been tested\n")"
[ "$has_code" -eq 1 ]  || missing+="$(L "・VS Code がありません → https://code.visualstudio.com/ から .deb を入れてください\n" "- VS Code: install the .deb from https://code.visualstudio.com/\n")"
[ -n "$chrome_cmd" ]   || missing+="$(L "・Google Chrome（または Edge）がありません → https://www.google.com/chrome/ から .deb を入れてください\n  （Firefox と Snap 版 Chromium では、エディタの保存と USB 書き込みが動きません）\n" "- Google Chrome (or Edge): install the .deb from https://www.google.com/chrome/\n  (Saving in the editor and writing over USB do not work in Firefox or the Snap version of Chromium)\n")"
if [ -n "$missing" ]; then
    ask "$(L "次のものが足りません。\n\n$missing\nこのまま続けますか？（足りないものに関係する作業は飛ばします）" "The following is missing.\n\n$missing\nContinue anyway? (Tasks that need the missing items are skipped)")" "$(L "続ける" "Continue")" "$(L "やめる" "Cancel")" || exit 0
fi

# ---- 2. やることを選ぶ ----
row() { # id 内容 済んでいるか(0/1) [既定でチェックするか]
    local check="TRUE" state
    state="$(L "未" "To do")"
    if [ "$3" -eq 1 ]; then check="FALSE"; state="$(L "済" "Done")"; fi
    [ "${4:-1}" -eq 0 ] && check="FALSE"
    ROWS+=("$check" "$1" "$2" "$state")
}
st() { "$@" && echo 1 || echo 0; }

busy_start "$(L "いまの状態を調べています…" "Checking the current state...")"
ROWS=()
row venv    "$(L "python3-venv を入れる（PlatformIO に必要）【管理者】" "Install python3-venv (needed by PlatformIO) [admin]")"           "$(st done_venv)"
row dialout  "$(L "dialout グループに入る（USB シリアルの権限）【管理者】" "Join the dialout group (permission for USB serial) [admin]")"         "$(st done_dialout)"
has_brltty && row brltty "$(L "brltty を外す（ESP32 の USB を横取りすることがある）【管理者】" "Remove brltty (it can take over the USB port of the ESP32) [admin]")" 0 0
row udev     "$(L "PlatformIO の udev ルールを入れる【管理者】" "Install the udev rules of PlatformIO [admin]")"                    "$(st done_udev)"
ufw_enabled && row ufw "$(L "ファイアウォールで UDP ${UDP_PORT} を許可（コンソール用）【管理者】" "Allow UDP ${UDP_PORT} in the firewall (for the console) [admin]")" 0
if [ "$has_code" -eq 1 ]; then
    row ext  "$(L "VS Code に PlatformIO IDE 拡張を入れる" "Install the PlatformIO IDE extension in VS Code")"                         "$(st done_ext)"
fi
row core     "$(L "PlatformIO Core を入れる（~/.platformio）" "Install PlatformIO Core (~/.platformio)")"                      "$(st done_core)"
row pkgs     "$(L "ESP32 のツールとライブラリを先にダウンロード（数分〜十数分）" "Download the ESP32 tools and libraries now (takes several minutes or more)")"   "$(st done_pkgs)"
row register "$(L "meridian-helper:// を登録（HTML を直接開いても動くように）" "Register meridian-helper:// (so the HTML files work when opened directly)")"     "$(st done_register)"
[ -n "$chrome_cmd" ] && row browser "$(L "既定のブラウザを Chrome にする" "Make Chrome the default browser")"           "$(st done_browser)"
if has_valkey; then
    row valkey "$(L "Valkey を起動する（Meridian_console.py の Valkey 用。必要なときだけ）" "Start Valkey (for Valkey of Meridian_console.py, only if needed)")" "$(st valkey_up)" 0
else
    row valkey "$(L "Valkey を入れて起動する（Meridian_console.py の Valkey 用。必要なときだけ）【管理者】" "Install and start Valkey (for Valkey of Meridian_console.py, only if needed) [admin]")" "$(st valkey_up)" 0
fi
[ "$has_code" -eq 1 ] && row vscode "$(L "最後に VS Code でプロジェクトを開く" "Open the project in VS Code at the end")"     0
busy_stop

CHOICE="$(zenity --list --checklist --title="$TITLE" --width=760 --height=520 \
    --text="$(L "実行する作業にチェックを入れてください。「済」は終わっている作業です。\n【管理者】の作業は、あとでまとめて 1 回だけパスワードを聞きます。" "Check the tasks to run. Tasks marked Done are already finished.\nThe password for all [admin] tasks is asked only once, later.")" \
    --column="$(L "実行" "Run")" --column="id" --column="$(L "作業" "Task")" --column="$(L "状態" "State")" --hide-column=2 --print-column=2 --separator=" " \
    "${ROWS[@]}" 2>/dev/null)" || { log "$(L "キャンセルされました" "Canceled")"; exit 0; }
want() { [[ " $CHOICE " == *" $1 "* ]]; }
log "$(L "選択" "Selected"): $CHOICE"

# ---- 3. 管理者の作業（まとめて 1 回） ----
ROOT_SH="$TMP/root.sh"
ROOT_LIST=""
printf 'set -u\nfail=0\nstep() { echo "== $1"; shift; "$@" || { echo "!! %s: $*"; fail=1; }; }\n' "$(L "失敗" "Failed")" >"$ROOT_SH"

if want venv; then
    echo 'step "python3-venv" bash -c "apt-get update && apt-get install -y python3-venv"' >>"$ROOT_SH"
    ROOT_LIST+="$(L "・apt で python3-venv を入れる\n" "- Install python3-venv with apt\n")"
fi
if want dialout; then
    printf 'step "dialout" usermod -aG dialout %q\n' "$USER" >>"$ROOT_SH"
    ROOT_LIST+="$(L "・ユーザー $USER を dialout グループに入れる\n" "- Add the user $USER to the dialout group\n")"
fi
if want brltty; then
    if ask "$(L "brltty は点字ディスプレイ用のソフトです。\n点字ディスプレイを使っていなければ、外しても困りません。\n\n外しますか？" "brltty is software for braille displays.\nIf you do not use a braille display, it is safe to remove it.\n\nRemove it?")" "$(L "外す" "Remove")" "$(L "外さない" "Keep")"; then
        echo 'step "brltty" apt-get remove -y brltty' >>"$ROOT_SH"
        ROOT_LIST+="$(L "・apt で brltty を外す\n" "- Remove brltty with apt\n")"
    else
        result "$(L "－ brltty: 外さないことにしました" "- brltty: kept")"
    fi
fi
if want udev; then
    if curl -fsSL "$UDEV_URL" -o "$TMP/udev.rules" 2>>"$LOG" && grep -q 'ATTRS{idVendor}' "$TMP/udev.rules"; then
        if zenity --text-info --title="$(L "udev ルールの中身（$UDEV_DST に入れます）" "Contents of the udev rules (installed as $UDEV_DST)")" --width=820 --height=560 \
            --filename="$TMP/udev.rules" --ok-label="$(L "この内容で入れる" "Install")" --cancel-label="$(L "入れない" "Do not install")" 2>/dev/null; then
            chmod 644 "$TMP/udev.rules"
            printf 'step "udev" install -m 0644 %q %q\n' "$TMP/udev.rules" "$UDEV_DST" >>"$ROOT_SH"
            echo 'step "udev reload" udevadm control --reload-rules' >>"$ROOT_SH"
            echo 'step "udev trigger" udevadm trigger' >>"$ROOT_SH"
            ROOT_LIST+="$(L "・udev ルールを $UDEV_DST に入れて読み込み直す\n" "- Install the udev rules as $UDEV_DST and reload them\n")"
        else
            result "$(L "－ udev ルール: 入れないことにしました" "- udev rules: not installed")"
        fi
    else
        result "$(L "✗ udev ルール: ダウンロードできませんでした（インターネット接続を確認）" "✗ udev rules: download failed (check the internet connection)")"
    fi
fi
if want valkey && ! has_valkey; then
    if apt_valkey; then
        # The package also starts Valkey at every boot (systemd): turned off, it is started only when needed (below)
        echo 'step "valkey" bash -c "apt-get update && apt-get install -y valkey-server valkey-tools"' >>"$ROOT_SH"
        echo 'step "valkey (no start at boot)" bash -c "systemctl disable --now valkey-server 2>/dev/null || true"' >>"$ROOT_SH"
        ROOT_LIST+="$(L "・apt で valkey-server と valkey-tools（valkey-cli）を入れる（起動時の自動起動は切ります）\n" "- Install valkey-server and valkey-tools (valkey-cli) with apt (automatic start at boot is turned off)\n")"
    else
        result "$(L "✗ Valkey: この Ubuntu の apt には valkey-server がないので、入れられませんでした（Ubuntu 24.04 以降にはあります。22.04 などは https://valkey.io/ を参照）" "✗ Valkey: not installed because apt of this Ubuntu has no valkey-server (available on Ubuntu 24.04 and later; for 22.04 and others see https://valkey.io/)")"
    fi
fi
if want ufw; then
    printf 'step "ufw" ufw allow %d/udp comment "Meridian console"\n' "$UDP_PORT" >>"$ROOT_SH"
    ROOT_LIST+="$(L "・ファイアウォール（ufw）で UDP $UDP_PORT の受信を許可する\n" "- Allow incoming UDP $UDP_PORT in the firewall (ufw)\n")"
fi
echo 'exit $fail' >>"$ROOT_SH"

if [ -n "$ROOT_LIST" ]; then
    if ask "$(L "次の作業を管理者権限で実行します。\n\n$ROOT_LIST\nこのあとパスワードを聞かれます。実行しますか？" "The following tasks are run with administrator rights.\n\n$ROOT_LIST\nYou are asked for your password next. Run them?")"; then
        if command -v pkexec >/dev/null 2>&1 && [ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]; then
            run_progress "$(L "管理者の作業を実行しています…（パスワードの画面が出たら入力してください）" "Running the administrator tasks... (enter your password when asked)")" pkexec bash "$ROOT_SH"
        else
            echo "$(L "管理者パスワードを入力してください:" "Enter the administrator password:")"
            sudo -v
            run_progress "$(L "管理者の作業を実行しています…" "Running the administrator tasks...")" sudo bash "$ROOT_SH"
        fi
        if [ $? -eq 0 ]; then
            result "$(L "✔ 管理者の作業: すべて成功" "✔ Administrator tasks: all succeeded")"
        else
            result "$(L "✗ 管理者の作業: 一部失敗（ログ $LOG を確認）" "✗ Administrator tasks: some failed (check the log $LOG)")"
        fi
    else
        result "$(L "－ 管理者の作業: 実行しませんでした" "- Administrator tasks: not run")"
    fi
fi

# ---- 4. ユーザーの作業 ----
if want ext; then
    if run_progress "$(L "VS Code に PlatformIO IDE 拡張を入れています…" "Installing the PlatformIO IDE extension in VS Code...")" code --install-extension platformio.platformio-ide; then
        result "$(L "✔ PlatformIO IDE 拡張" "✔ PlatformIO IDE extension")"
    else
        result "$(L "✗ PlatformIO IDE 拡張: 失敗" "✗ PlatformIO IDE extension: failed")"
    fi
fi

if want core; then
    if ! done_venv; then
        result "$(L "✗ PlatformIO Core: python3-venv がないので飛ばしました" "✗ PlatformIO Core: skipped because python3-venv is missing")"
    elif ask "$(L "PlatformIO の公式インストーラをダウンロードして実行します。\n\n$INSTALLER_URL\n\n入れる場所: $(esc "$PIO_HOME")\n（VS Code の拡張が初回に自動でやることと同じです）" "This downloads and runs the official PlatformIO installer.\n\n$INSTALLER_URL\n\nInstall location: $(esc "$PIO_HOME")\n(The VS Code extension does the same thing automatically on first start)")"; then
        if curl -fsSL "$INSTALLER_URL" -o "$TMP/get-platformio.py" 2>>"$LOG" &&
            run_progress "$(L "PlatformIO Core を入れています…" "Installing PlatformIO Core...")" python3 "$TMP/get-platformio.py"; then
            result "✔ PlatformIO Core"
        else
            result "$(L "✗ PlatformIO Core: 失敗（ログを確認）" "✗ PlatformIO Core: failed (check the log)")"
        fi
    else
        result "$(L "－ PlatformIO Core: 実行しませんでした" "- PlatformIO Core: not run")"
    fi
fi

if want pkgs; then
    if ! done_core; then
        result "$(L "✗ ESP32 ツールのダウンロード: PlatformIO Core がないので飛ばしました" "✗ ESP32 tools download: skipped because PlatformIO Core is missing")"
    elif ask "$(L "platformio.ini に書かれた ESP32 用のツールとライブラリをダウンロードします。\n（数百 MB、数分〜十数分かかります。ビルドや書き込みはしません）" "This downloads the ESP32 tools and libraries listed in platformio.ini.\n(Several hundred MB; takes several minutes or more. Nothing is built or written to the board)")"; then
        if run_progress "$(L "ESP32 用のツールとライブラリをダウンロードしています…（初回は時間がかかります）" "Downloading the ESP32 tools and libraries... (the first time takes a while)")" \
            "$PIO_BIN" pkg install -d "$PROJECT"; then
            result "$(L "✔ ESP32 ツールとライブラリ" "✔ ESP32 tools and libraries")"
        else
            result "$(L "✗ ESP32 ツールのダウンロード: 失敗（ログを確認）" "✗ ESP32 tools download: failed (check the log)")"
        fi
    else
        result "$(L "－ ESP32 ツールのダウンロード: 実行しませんでした" "- ESP32 tools download: not run")"
    fi
fi

if want register; then
    if ! done_core; then
        result "$(L "✗ meridian-helper:// の登録: PlatformIO Core がないので飛ばしました（Build が動かなくなるため）" "✗ Register meridian-helper://: skipped because PlatformIO Core is missing (Build would not work)")"
    elif run_progress "$(L "meridian-helper:// を登録しています…" "Registering meridian-helper://...")" "$PIO_PY" "$HELPER" --register; then
        result "$(L "✔ meridian-helper:// を登録（フォルダを移動したら登録し直してください）" "✔ meridian-helper:// registered. Register it again if you move the folder")"
    else
        result "$(L "✗ meridian-helper:// の登録: 失敗" "✗ Register meridian-helper://: failed")"
    fi
fi

if want browser; then
    if ask "$(L "既定のブラウザを Google Chrome に変えます。\n（PlatformIO の Open Config Editor などは既定のブラウザで開きます）" "This changes the default browser to Google Chrome.\n(Open Config Editor of PlatformIO and similar tasks open in the default browser)")" "$(L "変える" "Change")" "$(L "変えない" "Do not change")"; then
        if xdg-settings set default-web-browser google-chrome.desktop 2>>"$LOG"; then
            result "$(L "✔ 既定のブラウザ: Google Chrome" "✔ Default browser: Google Chrome")"
        else
            result "$(L "✗ 既定のブラウザ: 変更に失敗（設定 → 既定のアプリケーション で変えてください）" "✗ Default browser: could not be changed (change it in Settings → Default Applications)")"
        fi
    else
        result "$(L "－ 既定のブラウザ: 変えませんでした" "- Default browser: not changed")"
    fi
fi

if want valkey && has_valkey; then
    if run_progress "$(L "Valkey を起動しています…" "Starting Valkey...")" valkey_start; then
        result "$(L "✔ Valkey: 起動しました（ポート ${VALKEY_PORT}。キー: ${VALKEY_KEYS}）。パソコンを再起動すると止まります" "✔ Valkey: started (port $VALKEY_PORT, keys: $VALKEY_KEYS). It stops when the computer restarts")"
    else
        result "$(L "✗ Valkey: 起動に失敗（ログを確認）" "✗ Valkey: failed to start (check the log)")"
    fi
fi

# ---- 5. まとめ ----
NOTES=""
if want dialout && id -nG "$USER" | tr ' ' '\n' | grep -qx dialout && ! id -nG | tr ' ' '\n' | grep -qx dialout; then
    NOTES+="$(L "・dialout グループは、一度ログアウトしてログインし直すと有効になります。\n" "- The dialout group takes effect after you log out and log in again.\n")"
fi
want udev && NOTES+="$(L "・ESP32 をつないでいたら、USB を一度抜いて挿し直してください。\n" "- If the ESP32 is connected, unplug the USB cable and plug it in again.\n")"
[ ${#RESULTS[@]} -eq 0 ] && RESULTS+=("$(L "（実行した作業はありません）" "(No tasks were run)")")
SUMMARY="$(printf '%s\n' "${RESULTS[@]}")"
info "$(esc "$SUMMARY")\n\n$NOTES\n$(L "ログ" "Log"): $(esc "$LOG")"

if want vscode; then
    code "$PROJECT" >/dev/null 2>&1 &
    info "$(L "VS Code で Meridian_LITE_for_ESP32 を開きました。続けて画面で次を行ってください。\n\n1. 上に「Restricted Mode」と出たら、それを押して「Trust」（信頼する）を選ぶ\n2. 左端のアリのアイコン → Project Tasks の読み込みが終わるのを待つ\n3. esp32dev → Custom → Open Config Editor（または Open Console）" "Meridian_LITE_for_ESP32 was opened in VS Code. Continue there as follows.\n\n1. If Restricted Mode is shown at the top, click it and select Trust\n2. Click the ant icon on the left edge and wait until Project Tasks has loaded\n3. esp32dev → Custom → Open Config Editor (or Open Console)")"
fi

log "===== $(L "セットアップ終了" "Setup finished") ====="
