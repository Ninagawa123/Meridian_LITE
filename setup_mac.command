#!/bin/bash
# Meridian_LITE セットアップ（macOS 用）
#
#  使い方: ターミナルで  bash setup_mac.command
#    （ダブルクリックでも動きますが、ダウンロードしたファイルは macOS に止められることがあります）
#  - 最初に表示する言語（日本語 / English）を選びます
#  - 何をするかをチェックリストで選び、大事なところでは確認のダイアログを出します
#  - 済んでいる作業は「［済］」と表示され、最初は選ばれていません（何度実行しても安全）
#  - 管理者権限が必要な作業は、まとめて 1 回だけパスワードを聞きます
#  - ログ: このファイルと同じフォルダの setup_mac.log
#  ※ macOS 標準の bash 3.2 で動くように書いています

set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT="$SCRIPT_DIR/Meridian_LITE_for_ESP32"
HELPER="$PROJECT/tools/editor_helper.py"
PIO_HOME="${PLATFORMIO_CORE_DIR:-$HOME/.platformio}"
PIO_PY="$PIO_HOME/penv/bin/python"
PIO_BIN="$PIO_HOME/penv/bin/pio"
HELPER_APP="$HOME/Applications/Meridian Editor Helper.app"
LOG="$SCRIPT_DIR/setup_mac.log"
INSTALLER_URL="https://raw.githubusercontent.com/platformio/platformio-core-installer/master/get-platformio.py"
FIREWALL="/usr/libexec/ApplicationFirewall/socketfilterfw"
# Valkey of Meridian_console.py (same server: REDIS_PORT, _VALKEY_DEFAULT_KEYS)
VALKEY_PORT=6379
VALKEY_KEYS="merikey_psclon_sub merikey_psclon_pub"

if [ "$(id -u)" -eq 0 ]; then
    echo "sudo を付けずに、普通のユーザーで実行してください（必要なときだけパスワードを聞きます）。"
    echo "Run this as a normal user, without sudo (the password is asked only when needed)."
    exit 1
fi

# ---- 表示する言語 ----
# L "Japanese" "English" -> the text of the selected language
UI_LANG=en
L() { if [ "$UI_LANG" = ja ]; then printf '%s' "$1"; else printf '%s' "$2"; fi; }
# Ask for the language. The default button is the language of macOS; Cancel (or Esc) ends the setup
case "$(defaults read -g AppleLanguages 2>/dev/null | sed -n 2p)" in *ja*) lang_default="日本語" ;; *) lang_default="English" ;; esac
case "$(osascript - "$lang_default" <<'EOF' 2>/dev/null
on run argv
    try
        display dialog "表示する言語を選んでください。" & linefeed & "Select a language." buttons {"やめる / Cancel", "English", "日本語"} default button (item 1 of argv) cancel button 1 with title "Meridian_LITE Setup"
        return button returned of result
    on error
        return "CANCEL"
    end try
end run
EOF
)" in
    日本語)  UI_LANG=ja ;;
    English) UI_LANG=en ;;
    *)       exit 0 ;;
esac
TITLE="$(L "Meridian_LITE セットアップ" "Meridian_LITE Setup")"

TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT
RESULTS=""

# ---- 小さな道具（ダイアログは osascript） ----
log()    { printf '%s %s\n' "$(date '+%F %T')" "$*" | tee -a "$LOG"; }
result() { RESULTS="${RESULTS}$1"$'\n'; log "$1"; }

# ask "本文" [OKボタン] [やめるボタン]  → OK なら 0
ask() {
    local r
    r="$(osascript - "$(printf '%b' "$1")" "${2:-$(L "実行する" "Run")}" "${3:-$(L "やめる" "Cancel")}" "$TITLE" <<'EOF' 2>/dev/null
on run argv
    try
        display dialog (item 1 of argv) buttons {item 3 of argv, item 2 of argv} default button 2 cancel button 1 with title (item 4 of argv)
        return "OK"
    on error
        return "CANCEL"
    end try
end run
EOF
)"
    [ "$r" = "OK" ]
}
info() {
    osascript - "$(printf '%b' "$1")" "$TITLE" <<'EOF' >/dev/null 2>&1
on run argv
    display dialog (item 1 of argv) buttons {"OK"} default button 1 with title (item 2 of argv)
end run
EOF
}
notify() {
    osascript - "$1" "$TITLE" <<'EOF' >/dev/null 2>&1
on run argv
    display notification (item 1 of argv) with title (item 2 of argv)
end run
EOF
}

# コマンドを実行し、その間は端末に進捗バー・経過時間・出力の最後の行を出す。出力はログへ。終わったら通知を出す
#  （完了率は取れないので、バーは左右に動いて「動いている」ことだけを示す）
run_step() {
    local text="$1"; shift
    log "RUN: $*"
    echo "---- $text ----"
    local out="$TMP/step.out" working
    working="$(L "処理中" "Working")"
    : >"$out"
    "$@" >"$out" 2>&1 </dev/null &
    local pid=$! start=$SECONDS pos=0 dir=1 width=24 block=6 bar i e last cols rc
    trap 'kill "$pid" 2>/dev/null; printf "\n"; exit 130' INT TERM
    while kill -0 "$pid" 2>/dev/null; do
        bar=""
        i=0
        while [ $i -lt $width ]; do
            if [ $i -ge $pos ] && [ $i -lt $((pos + block)) ]; then bar="$bar#"; else bar="$bar-"; fi
            i=$((i + 1))
        done
        pos=$((pos + dir))
        if [ $pos -le 0 ] || [ $pos -ge $((width - block)) ]; then dir=$((-dir)); fi
        e=$((SECONDS - start))
        cols=$(tput cols 2>/dev/null || echo 80)
        last="$(tail -n 1 "$out" 2>/dev/null | tr '\r' '\n' | tail -n 1)"
        last="${last:0:$((cols > 60 ? cols - 46 : 14))}"
        printf '\r\033[K[%s] %s %02d:%02d  %s' "$bar" "$working" $((e / 60)) $((e % 60)) "$last"
        sleep 0.3
    done
    wait "$pid"
    rc=$?
    trap - INT TERM
    e=$((SECONDS - start))
    printf '\r\033[K'
    cat "$out" >>"$LOG"
    if [ "$rc" -eq 0 ]; then
        printf "$(L '✔ %s（%02d:%02d）' '✔ %s (%02d:%02d)')\n" "$text" $((e / 60)) $((e % 60))
        notify "$(L "完了: $text" "Done: $text")"
    else
        printf "$(L '✗ %s: 失敗（%02d:%02d）。出力の最後:' '✗ %s: failed (%02d:%02d). Last lines of the output:')\n" "$text" $((e / 60)) $((e % 60))
        tail -n 20 "$out"
        notify "$(L "失敗: $text" "Failed: $text")"
    fi
    log "$([ "$rc" -eq 0 ] && echo DONE || echo FAILED): $text $(L "(経過 ${e} 秒 / 終了コード $rc)" "(${e} s / exit code $rc)")"
    return "$rc"
}

# ---- いまの状態を調べる ----
CODE_BIN="$(command -v code || true)"
for app in "/Applications/Visual Studio Code.app" "$HOME/Applications/Visual Studio Code.app"; do
    [ -z "$CODE_BIN" ] && [ -x "$app/Contents/Resources/app/bin/code" ] && CODE_BIN="$app/Contents/Resources/app/bin/code"
done
BREW_BIN="$(command -v brew || true)"
for b in /opt/homebrew/bin/brew /usr/local/bin/brew; do
    [ -z "$BREW_BIN" ] && [ -x "$b" ] && BREW_BIN="$b"
done
has_chrome=0
for app in "/Applications/Google Chrome.app" "$HOME/Applications/Google Chrome.app" "/Applications/Microsoft Edge.app"; do
    [ -d "$app" ] && has_chrome=1
done

done_clt()      { xcode-select -p >/dev/null 2>&1; }
done_ext()      { [ -n "$CODE_BIN" ] && "$CODE_BIN" --list-extensions 2>/dev/null | grep -qix platformio.platformio-ide; }
done_core()     { [ -x "$PIO_PY" ] && [ -x "$PIO_BIN" ]; }
done_pkgs()     { ls -d "$PIO_HOME"/platforms/espressif32* >/dev/null 2>&1 && [ -d "$PROJECT/.pio/libdeps" ]; }
done_register() { [ -d "$HELPER_APP" ]; }
fw_enabled()    { "$FIREWALL" --getglobalstate 2>/dev/null | grep -qiE 'enabled|有効'; }
# "Block all incoming connections": then per-app permission has no effect
fw_blockall()   { "$FIREWALL" --getblockall 2>/dev/null | grep -qiE 'enabled|有効'; }
# Programs that open the console's UDP socket: the real python of PlatformIO and, for framework / CLT Pythons,
# .../Resources/Python.app/Contents/MacOS/Python (the process that actually runs). One path per line
pio_fw_paths() {
    "$PIO_PY" -c 'import os,sys
paths = [os.path.realpath(sys.executable)]
app = os.path.join(sys.base_prefix, "Resources", "Python.app", "Contents", "MacOS", "Python")
if os.path.isfile(app):
    paths.append(os.path.realpath(app))
print("\n".join(dict.fromkeys(paths)))' 2>/dev/null
}
# Whether the program is in the firewall list with "Allow incoming connections" (--listapps: a "N : path" line,
# then the state on the next line). A program inside an .app bundle may be listed as the bundle.
# --getappblocked is not used: it answers "permitted" also for programs that are not in the list at all
fw_app_allowed() {
    "$FIREWALL" --listapps 2>/dev/null | awk -v p="$1" '
        found { exit ($0 ~ /Allow incoming/) ? 0 : 1 }
        {
            line = $0
            if (!sub(/^ *[0-9]+ : /, "", line)) next
            sub(/ +$/, "", line)
            if (line == p || (line ~ /\.app$/ && index(p, line "/") == 1)) found = 1
        }
        END { if (!found) exit 1 }'
}
# Done when every program of pio_fw_paths is allowed
done_firewall() {
    local paths p
    paths="$(pio_fw_paths)"
    [ -n "$paths" ] || return 1
    while IFS= read -r p; do
        [ -z "$p" ] && continue
        fw_app_allowed "$p" || return 1
    done <<< "$paths"
}

# ---- Valkey (for Meridian_console.py) ----
# Path of a Valkey program (PATH, then Homebrew: a double-clicked script may not have Homebrew in PATH)
valkey_bin() {
    local p
    p="$(command -v "$1" 2>/dev/null)" && { echo "$p"; return 0; }
    for p in "/opt/homebrew/bin/$1" "/usr/local/bin/$1"; do
        [ -x "$p" ] && { echo "$p"; return 0; }
    done
    return 1
}
# A server answers on the Valkey port (same check as the status of Meridian_console.py)
valkey_up() { (exec 3<>"/dev/tcp/127.0.0.1/$VALKEY_PORT") 2>/dev/null; }
# Start Valkey like the Start button of Meridian_console.py (no save file, in /tmp). It runs until shutdown or restart.
# Already running: not started again. Then creates the keys of the console (hash of 90 zeros) that do not exist yet
valkey_start() {
    local server cli key i fields
    if valkey_up; then
        echo "$(L "Valkey はすでに動いています（ポート ${VALKEY_PORT}）" "Valkey is already running (port $VALKEY_PORT)")"
    else
        server="$(valkey_bin valkey-server)" || { echo "$(L "valkey-server が見つかりません" "valkey-server not found")"; return 1; }
        "$server" --port "$VALKEY_PORT" --save "" --dir /tmp --dbfilename valkey_meridis.rdb --daemonize yes || return 1
        i=0
        until valkey_up; do
            i=$((i + 1))
            [ $i -ge 50 ] && { echo "$(L "Valkey が 5 秒たっても応答しません" "Valkey did not respond within 5 s")"; return 1; }
            sleep 0.1
        done
        echo "$(L "Valkey を起動しました（ポート ${VALKEY_PORT}）" "Valkey started (port $VALKEY_PORT)")"
    fi
    cli="$(valkey_bin valkey-cli)" || { echo "$(L "valkey-cli が見つからないので、キーを作れませんでした" "valkey-cli not found: the keys were not created")"; return 1; }
    fields=""
    i=0
    while [ $i -lt 90 ]; do fields="$fields $i 0"; i=$((i + 1)); done
    for key in $VALKEY_KEYS; do
        if [ "$("$cli" -p "$VALKEY_PORT" exists "$key")" = "0" ]; then
            "$cli" -p "$VALKEY_PORT" hset "$key" $fields >/dev/null || return 1
        fi
        echo "$(L "キーの準備ができました: $key" "Key ready: $key")"
    done
}

if [ ! -f "$PROJECT/platformio.ini" ] || [ ! -f "$HELPER" ]; then
    info "$(L "Meridian_LITE_for_ESP32 フォルダが見つかりません。\n\nこのスクリプトは meridian_config_editor.html と同じフォルダに置いて実行してください。\n\n探した場所: $PROJECT" "The Meridian_LITE_for_ESP32 folder was not found.\n\nPut this script in the same folder as meridian_config_editor.html and run it there.\n\nSearched: $PROJECT")"
    exit 1
fi

log "===== $(L "セットアップ開始" "Setup started") (macOS $(sw_vers -productVersion) / $(uname -m)) ====="

# ---- 1. 必要なアプリの確認 ----
missing=""
[ -n "$CODE_BIN" ]      || missing="${missing}$(L "・VS Code がありません → https://code.visualstudio.com/ から入れてください\n" "- VS Code: install it from https://code.visualstudio.com/\n")"
[ "$has_chrome" -eq 1 ] || missing="${missing}$(L "・Google Chrome（または Edge）がありません → https://www.google.com/chrome/ から入れてください\n  （Safari と Firefox では、エディタの保存と USB 書き込みが動きません）\n" "- Google Chrome (or Edge): install it from https://www.google.com/chrome/\n  (Saving in the editor and writing over USB do not work in Safari or Firefox)\n")"
if [ -n "$missing" ]; then
    ask "$(L "次のものが足りません。\n\n${missing}\nこのまま続けますか？（足りないものに関係する作業は飛ばします）" "The following is missing.\n\n${missing}\nContinue anyway? (Tasks that need the missing items are skipped)")" "$(L "続ける" "Continue")" "$(L "やめる" "Cancel")" || exit 0
fi

# ---- 2. やることを選ぶ ----
# 1 行 = "id|内容|済んでいるか(0/1)|既定で選ぶか(0/1)"
TASKS=""
add() { TASKS="${TASKS}$1|$2|$3|${4:-1}"$'\n'; }
st()  { "$@" && echo 1 || echo 0; }

echo "$(L "いまの状態を調べています…（数秒かかることがあります）" "Checking the current state... (this may take a few seconds)")"
add clt      "$(L "コマンドライン・デベロッパツールを入れる（python3 と git。PlatformIO に必要）" "Install the Command Line Developer Tools (python3 and git, needed by PlatformIO)")" "$(st done_clt)"
[ -n "$CODE_BIN" ] && add ext "$(L "VS Code に PlatformIO IDE 拡張を入れる" "Install the PlatformIO IDE extension in VS Code")" "$(st done_ext)"
add core     "$(L "PlatformIO Core を入れる（~/.platformio）" "Install PlatformIO Core (~/.platformio)")"                     "$(st done_core)"
add pkgs     "$(L "ESP32 のツールとライブラリを先にダウンロード（数分〜十数分）" "Download the ESP32 tools and libraries now (takes several minutes or more)")"  "$(st done_pkgs)"
add register "$(L "meridian-helper:// を登録（HTML を直接開いても動くように）" "Register meridian-helper:// (so the HTML files work when opened directly)")"    "$(st done_register)"
fw_enabled && add firewall "$(L "ファイアウォールで PlatformIO の Python の受信を許可（コンソール用）【管理者】" "Allow incoming data for the Python of PlatformIO in the firewall (for the console) [admin]")" "$(st done_firewall)"
if valkey_bin valkey-server >/dev/null; then valkey_text="$(L "Valkey を起動する" "Start Valkey")"; else valkey_text="$(L "Valkey を入れて起動する" "Install and start Valkey")"; fi
add valkey   "${valkey_text}$(L "（Meridian_console.py の Valkey 用。必要なときだけ）" " (for Valkey of Meridian_console.py, only if needed)")"   "$(st valkey_up)" 0
[ -n "$CODE_BIN" ] && add vscode "$(L "最後に VS Code でプロジェクトを開く" "Open the project in VS Code at the end")" 0

LABELS=(); DEFAULTS=(); IDS=()
while IFS='|' read -r id text isdone def; do
    [ -z "$id" ] && continue
    if [ "$isdone" -eq 1 ]; then label="$(L "［済］" "[Done] ")$text"; else label="$(L "［未］" "[To do] ")$text"; fi
    IDS+=("$id"); LABELS+=("$label")
    [ "$isdone" -eq 0 ] && [ "$def" -eq 1 ] && DEFAULTS+=("$label")
done <<< "$TASKS"

LIST_PROMPT="$(L "実行する作業を選んでください（⌘ を押しながらクリックで複数選べます）。「［済］」は終わっている作業です。" "Select the tasks to run (Command-click to select more than one). [Done] marks finished tasks.")"
CHOICE_TEXT="$(osascript - "$TITLE" "$LIST_PROMPT" "$(L "実行" "Run")" "$(L "やめる" "Cancel")" "${#LABELS[@]}" "${LABELS[@]}" ${DEFAULTS[@]+"${DEFAULTS[@]}"} <<'EOF' 2>/dev/null
on run argv
    set n to (item 5 of argv) as integer
    set labelList to items 6 thru (n + 5) of argv
    set defList to {}
    if (count of argv) > (n + 5) then set defList to items (n + 6) thru -1 of argv
    set r to choose from list labelList with title (item 1 of argv) with prompt (item 2 of argv) default items defList OK button name (item 3 of argv) cancel button name (item 4 of argv) with multiple selections allowed and empty selection allowed
    if r is false then return "CANCEL"
    set text item delimiters to linefeed
    return r as text
end run
EOF
)"
if [ "$CHOICE_TEXT" = "CANCEL" ]; then log "$(L "キャンセルされました" "Canceled")"; exit 0; fi

CHOICE=" "
i=0
while [ $i -lt ${#LABELS[@]} ]; do
    if printf '%s\n' "$CHOICE_TEXT" | grep -qxF "${LABELS[$i]}"; then CHOICE="$CHOICE${IDS[$i]} "; fi
    i=$((i + 1))
done
want() { case "$CHOICE" in *" $1 "*) return 0 ;; *) return 1 ;; esac; }
log "$(L "選択:" "Selected:")$CHOICE"

# ---- 3. コマンドライン・デベロッパツール ----
if want clt; then
    if ask "$(L "Apple のコマンドライン・デベロッパツールを入れます。\n\nこのあと macOS のインストール画面が出るので「インストール」を押してください。\n終わるまで数分〜十数分かかります。\n\n終わったら、このスクリプトをもう一度実行してください（続きの作業ができます）。" "This installs the Command Line Developer Tools from Apple.\n\nmacOS shows an installation window next. Press Install in it.\nIt takes several minutes or more.\n\nWhen it is finished, run this script again to continue.")"; then
        xcode-select --install >>"$LOG" 2>&1
        result "$(L "… コマンドライン・デベロッパツール: インストール画面を開きました。終わったらもう一度実行してください" "… Command Line Developer Tools: the installation window was opened. Run this script again when it is finished")"
        info "$(L "インストール画面を開きました。\n\nインストールが終わったら、このスクリプトをもう一度実行してください。" "The installation window was opened.\n\nWhen the installation is finished, run this script again.")"
        exit 0
    else
        result "$(L "－ コマンドライン・デベロッパツール: 実行しませんでした" "- Command Line Developer Tools: not run")"
    fi
fi

# ---- 4. ユーザーの作業 ----
if want ext; then
    if run_step "$(L "PlatformIO IDE 拡張" "PlatformIO IDE extension")" "$CODE_BIN" --install-extension platformio.platformio-ide; then
        result "$(L "✔ PlatformIO IDE 拡張" "✔ PlatformIO IDE extension")"
    else
        result "$(L "✗ PlatformIO IDE 拡張: 失敗" "✗ PlatformIO IDE extension: failed")"
    fi
fi

if want core; then
    if ! done_clt; then
        result "$(L "✗ PlatformIO Core: python3 がないので飛ばしました（先にコマンドライン・デベロッパツールを入れてください）" "✗ PlatformIO Core: skipped because python3 is missing (install the Command Line Developer Tools first)")"
    elif ask "$(L "PlatformIO の公式インストーラをダウンロードして実行します。\n\n$INSTALLER_URL\n\n入れる場所: $PIO_HOME\n（VS Code の拡張が初回に自動でやることと同じです）" "This downloads and runs the official PlatformIO installer.\n\n$INSTALLER_URL\n\nInstall location: $PIO_HOME\n(The VS Code extension does the same thing automatically on first start)")"; then
        if curl -fsSL "$INSTALLER_URL" -o "$TMP/get-platformio.py" 2>>"$LOG" &&
            run_step "PlatformIO Core" /usr/bin/python3 "$TMP/get-platformio.py"; then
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
    elif ask "$(L "platformio.ini に書かれた ESP32 用のツールとライブラリをダウンロードします。\n（数百 MB、数分〜十数分かかります。ビルドや書き込みはしません）\n\n処理中はターミナルに進捗バーと経過時間が出ます。" "This downloads the ESP32 tools and libraries listed in platformio.ini.\n(Several hundred MB; takes several minutes or more. Nothing is built or written to the board)\n\nA progress bar and the elapsed time are shown in Terminal.")"; then
        if run_step "$(L "ESP32 ツールとライブラリ" "ESP32 tools and libraries")" "$PIO_BIN" pkg install -d "$PROJECT"; then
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
    elif run_step "$(L "meridian-helper:// の登録" "Register meridian-helper://")" "$PIO_PY" "$HELPER" --register; then
        result "$(L "✔ meridian-helper:// を登録（~/Applications/Meridian Editor Helper.app。フォルダを移動したら登録し直してください）" "✔ meridian-helper:// registered (~/Applications/Meridian Editor Helper.app). Register it again if you move the folder")"
    else
        result "$(L "✗ meridian-helper:// の登録: 失敗" "✗ Register meridian-helper://: failed")"
    fi
fi

if want valkey; then
    if ! valkey_bin valkey-server >/dev/null; then
        if [ -z "$BREW_BIN" ]; then
            result "$(L "✗ Valkey: Homebrew がないので入れられませんでした（https://brew.sh/ から Homebrew を入れて、もう一度実行してください）" "✗ Valkey: not installed because Homebrew is missing (install Homebrew from https://brew.sh/ and run this script again)")"
        elif ask "$(L "Homebrew で Valkey を入れます（brew install valkey）。\n\n入れたあと、Meridian_console.py と同じ設定で起動します。" "This installs Valkey with Homebrew (brew install valkey).\n\nIt is then started with the same settings as Meridian_console.py.")"; then
            run_step "$(L "Valkey のインストール" "Install Valkey")" "$BREW_BIN" install valkey || result "$(L "✗ Valkey: インストールに失敗（ログを確認）" "✗ Valkey: installation failed (check the log)")"
        else
            result "$(L "－ Valkey: 実行しませんでした" "- Valkey: not run")"
        fi
    fi
    if valkey_bin valkey-server >/dev/null; then
        if run_step "$(L "Valkey の起動" "Start Valkey")" valkey_start; then
            result "$(L "✔ Valkey: 起動しました（ポート ${VALKEY_PORT}。キー: ${VALKEY_KEYS}）。パソコンを再起動すると止まります" "✔ Valkey: started (port $VALKEY_PORT, keys: $VALKEY_KEYS). It stops when the computer restarts")"
        else
            result "$(L "✗ Valkey: 起動に失敗（ログを確認）" "✗ Valkey: failed to start (check the log)")"
        fi
    fi
fi

# ---- 5. 管理者の作業（ファイアウォール） ----
if want firewall; then
    FW_PATHS="$(pio_fw_paths)"
    if [ -z "$FW_PATHS" ]; then
        result "$(L "✗ ファイアウォール: PlatformIO の Python が見つからないので飛ばしました" "✗ Firewall: skipped because the Python of PlatformIO was not found")"
    elif ask "$(L "macOS のファイアウォールが有効です。\nコンソールがボードからのデータ（UDP）を受け取れるように、次のプログラムの受信を許可します。\n\n$FW_PATHS\n\nこのあとパスワードを聞かれます。" "The macOS firewall is on.\nTo let the console receive data (UDP) from the board, this allows incoming connections for the following programs.\n\n$FW_PATHS\n\nYou are asked for your password next.")"; then
        : >"$TMP/root.sh"
        while IFS= read -r fw_path; do
            [ -n "$fw_path" ] && printf '%q --add %q\n%q --unblockapp %q\n' "$FIREWALL" "$fw_path" "$FIREWALL" "$fw_path" >>"$TMP/root.sh"
        done <<< "$FW_PATHS"
        # The root shell may not write into ~/Documents etc. (macOS privacy protection), so it writes only into $TMP.
        # The file is created here by the user, so it stays readable; it is copied into the log afterwards
        : >"$TMP/root.log"
        fw_rc=0
        fw_err="$(osascript - "$TMP/root.sh" "$TMP/root.log" <<'EOF' 2>&1 >/dev/null
on run argv
    do shell script "bash " & quoted form of (item 1 of argv) & " >> " & quoted form of (item 2 of argv) & " 2>&1" with administrator privileges
end run
EOF
)" || fw_rc=$?
        cat "$TMP/root.log" >>"$LOG"
        if [ "$fw_rc" -eq 0 ]; then
            # Check each program in the firewall list (fw_app_allowed)
            fw_blocked=""
            while IFS= read -r fw_path; do
                [ -z "$fw_path" ] && continue
                fw_app_allowed "$fw_path" || fw_blocked="${fw_blocked}${fw_path} "
            done <<< "$FW_PATHS"
            if [ -z "$fw_blocked" ]; then
                result "$(L "✔ ファイアウォール: PlatformIO の Python の受信を許可" "✔ Firewall: incoming connections allowed for the Python of PlatformIO")"
            else
                result "$(L "✗ ファイアウォール: 許可を確認できませんでした: ${fw_blocked}（システム設定 → ネットワーク → ファイアウォール → オプション で確認してください）" "✗ Firewall: could not confirm the permission: ${fw_blocked}(check System Settings → Network → Firewall → Options)")"
            fi
        else
            log "osascript ($(L "終了コード" "exit code") $fw_rc): $fw_err"
            case "$fw_err" in
                *-128*) result "$(L "－ ファイアウォール: パスワード入力がキャンセルされました（初回に出る「受信を許可しますか？」で「許可」を押しても同じです）" "- Firewall: the password entry was canceled (you can also press Allow when macOS first asks about incoming connections)")" ;;
                *)      result "$(L "✗ ファイアウォール: 失敗しました（${fw_err:-原因不明}。詳しくはログを確認）" "✗ Firewall: failed (${fw_err:-unknown cause}; see the log for details)")" ;;
            esac
        fi
    else
        result "$(L "－ ファイアウォール: 実行しませんでした" "- Firewall: not run")"
    fi
fi
if fw_enabled && fw_blockall; then
    result "$(L "⚠ ファイアウォール:「外部からの接続をすべてブロック」がオンです。この設定ではプログラムごとの許可が効かず、コンソールはボードからのデータを受け取れません（システム設定 → ネットワーク → ファイアウォール → オプション でオフにしてください）" "⚠ Firewall: Block all incoming connections is on. With this setting the permission of each program has no effect, and the console cannot receive data from the board (turn it off in System Settings → Network → Firewall → Options)")"
fi

# ---- 6. まとめ ----
NOTES="$(L "・ESP32 をつないで、ターミナルで  ls /dev/cu.*  を実行すると、\n  /dev/cu.usbserial-… や /dev/cu.SLAB_USBtoUART などが出れば USB は使えます。\n  出ないときは、USB ケーブル（データ通信できるもの）と、USB シリアルのドライバ（CP210x / CH340）を確認してください。\n" "- Connect the ESP32 and run  ls /dev/cu.*  in Terminal.\n  USB works if /dev/cu.usbserial-… , /dev/cu.SLAB_USBtoUART or similar is listed.\n  If not, check the USB cable (it must support data) and the USB serial driver (CP210x / CH340).\n")"
[ -z "$RESULTS" ] && RESULTS="$(L "（実行した作業はありません）" "(No tasks were run)")"$'\n'
info "${RESULTS}\n${NOTES}\n$(L "ログ" "Log"): $LOG"

if want vscode; then
    open -a "Visual Studio Code" "$PROJECT" 2>>"$LOG" || "$CODE_BIN" "$PROJECT" >/dev/null 2>&1 &
    info "$(L "VS Code で Meridian_LITE_for_ESP32 を開きました。続けて画面で次を行ってください。\n\n1. 「このフォルダ内のファイルの作成者を信頼しますか？」と出たら「はい、作成者を信頼します」\n2. 左端のアリのアイコン → Project Tasks の読み込みが終わるのを待つ\n3. esp32dev → Custom → Open Config Editor（または Open Console）" "Meridian_LITE_for_ESP32 was opened in VS Code. Continue there as follows.\n\n1. If VS Code asks whether you trust the authors of the files in this folder, select: Yes, I trust the authors\n2. Click the ant icon on the left edge and wait until Project Tasks has loaded\n3. esp32dev → Custom → Open Config Editor (or Open Console)")"
fi

log "===== $(L "セットアップ終了" "Setup finished") ====="
