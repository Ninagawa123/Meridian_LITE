#!/bin/bash
# Meridian_LITE セットアップ（macOS 用）
#
#  使い方: ターミナルで  bash setup_mac.command
#    （ダブルクリックでも動きますが、ダウンロードしたファイルは macOS に止められることがあります）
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
TITLE="Meridian_LITE セットアップ"

if [ "$(id -u)" -eq 0 ]; then
    echo "sudo を付けずに、普通のユーザーで実行してください（必要なときだけパスワードを聞きます）。"
    exit 1
fi

TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT
RESULTS=""

# ---- 小さな道具（ダイアログは osascript） ----
log()    { printf '%s %s\n' "$(date '+%F %T')" "$*" | tee -a "$LOG"; }
result() { RESULTS="${RESULTS}$1"$'\n'; log "$1"; }

# ask "本文" [OKボタン] [やめるボタン]  → OK なら 0
ask() {
    local r
    r="$(osascript - "$(printf '%b' "$1")" "${2:-実行する}" "${3:-やめる}" "$TITLE" <<'EOF' 2>/dev/null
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
    local out="$TMP/step.out"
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
        printf '\r\033[K[%s] 処理中 %02d:%02d  %s' "$bar" $((e / 60)) $((e % 60)) "$last"
        sleep 0.3
    done
    wait "$pid"
    rc=$?
    trap - INT TERM
    e=$((SECONDS - start))
    printf '\r\033[K'
    cat "$out" >>"$LOG"
    if [ "$rc" -eq 0 ]; then
        printf '✔ %s（%02d:%02d）\n' "$text" $((e / 60)) $((e % 60))
        notify "完了: $text"
    else
        printf '✗ %s: 失敗（%02d:%02d）。出力の最後:\n' "$text" $((e / 60)) $((e % 60))
        tail -n 20 "$out"
        notify "失敗: $text"
    fi
    log "$([ "$rc" -eq 0 ] && echo DONE || echo FAILED): $text (経過 ${e} 秒 / 終了コード $rc)"
    return "$rc"
}

# ---- いまの状態を調べる ----
CODE_BIN="$(command -v code || true)"
for app in "/Applications/Visual Studio Code.app" "$HOME/Applications/Visual Studio Code.app"; do
    [ -z "$CODE_BIN" ] && [ -x "$app/Contents/Resources/app/bin/code" ] && CODE_BIN="$app/Contents/Resources/app/bin/code"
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

if [ ! -f "$PROJECT/platformio.ini" ] || [ ! -f "$HELPER" ]; then
    info "Meridian_LITE_for_ESP32 フォルダが見つかりません。\n\nこのスクリプトは meridian_config_editor.html と同じフォルダに置いて実行してください。\n\n探した場所: $PROJECT"
    exit 1
fi

log "===== セットアップ開始 (macOS $(sw_vers -productVersion) / $(uname -m)) ====="

# ---- 1. 必要なアプリの確認 ----
missing=""
[ -n "$CODE_BIN" ]      || missing="${missing}・VS Code がありません → https://code.visualstudio.com/ から入れてください\n"
[ "$has_chrome" -eq 1 ] || missing="${missing}・Google Chrome（または Edge）がありません → https://www.google.com/chrome/ から入れてください\n  （Safari と Firefox では、エディタの保存と USB 書き込みが動きません）\n"
if [ -n "$missing" ]; then
    ask "次のものが足りません。\n\n${missing}\nこのまま続けますか？（足りないものに関係する作業は飛ばします）" "続ける" "やめる" || exit 0
fi

# ---- 2. やることを選ぶ ----
# 1 行 = "id|内容|済んでいるか(0/1)|既定で選ぶか(0/1)"
TASKS=""
add() { TASKS="${TASKS}$1|$2|$3|${4:-1}"$'\n'; }
st()  { "$@" && echo 1 || echo 0; }

echo "いまの状態を調べています…（数秒かかることがあります）"
add clt      "コマンドライン・デベロッパツールを入れる（python3 と git。PlatformIO に必要）" "$(st done_clt)"
[ -n "$CODE_BIN" ] && add ext "VS Code に PlatformIO IDE 拡張を入れる" "$(st done_ext)"
add core     "PlatformIO Core を入れる（~/.platformio）"                     "$(st done_core)"
add pkgs     "ESP32 のツールとライブラリを先にダウンロード（数分〜十数分）"  "$(st done_pkgs)"
add register "meridian-helper:// を登録（HTML を直接開いても動くように）"    "$(st done_register)"
fw_enabled && add firewall "ファイアウォールで PlatformIO の Python の受信を許可（コンソール用）【管理者】" "$(st done_firewall)"
[ -n "$CODE_BIN" ] && add vscode "最後に VS Code でプロジェクトを開く" 0

LABELS=(); DEFAULTS=(); IDS=()
while IFS='|' read -r id text isdone def; do
    [ -z "$id" ] && continue
    if [ "$isdone" -eq 1 ]; then label="［済］$text"; else label="［未］$text"; fi
    IDS+=("$id"); LABELS+=("$label")
    [ "$isdone" -eq 0 ] && [ "$def" -eq 1 ] && DEFAULTS+=("$label")
done <<< "$TASKS"

CHOICE_TEXT="$(osascript - "$TITLE" "${#LABELS[@]}" "${LABELS[@]}" ${DEFAULTS[@]+"${DEFAULTS[@]}"} <<'EOF' 2>/dev/null
on run argv
    set n to (item 2 of argv) as integer
    set labelList to items 3 thru (n + 2) of argv
    set defList to {}
    if (count of argv) > (n + 2) then set defList to items (n + 3) thru -1 of argv
    set r to choose from list labelList with title (item 1 of argv) with prompt "実行する作業を選んでください（⌘ を押しながらクリックで複数選べます）。「［済］」は終わっている作業です。" default items defList OK button name "実行" cancel button name "やめる" with multiple selections allowed and empty selection allowed
    if r is false then return "CANCEL"
    set text item delimiters to linefeed
    return r as text
end run
EOF
)"
if [ "$CHOICE_TEXT" = "CANCEL" ]; then log "キャンセルされました"; exit 0; fi

CHOICE=" "
i=0
while [ $i -lt ${#LABELS[@]} ]; do
    if printf '%s\n' "$CHOICE_TEXT" | grep -qxF "${LABELS[$i]}"; then CHOICE="$CHOICE${IDS[$i]} "; fi
    i=$((i + 1))
done
want() { case "$CHOICE" in *" $1 "*) return 0 ;; *) return 1 ;; esac; }
log "選択:$CHOICE"

# ---- 3. コマンドライン・デベロッパツール ----
if want clt; then
    if ask "Apple のコマンドライン・デベロッパツールを入れます。\n\nこのあと macOS のインストール画面が出るので「インストール」を押してください。\n終わるまで数分〜十数分かかります。\n\n終わったら、このスクリプトをもう一度実行してください（続きの作業ができます）。"; then
        xcode-select --install >>"$LOG" 2>&1
        result "… コマンドライン・デベロッパツール: インストール画面を開きました。終わったらもう一度実行してください"
        info "インストール画面を開きました。\n\nインストールが終わったら、このスクリプトをもう一度実行してください。"
        exit 0
    else
        result "－ コマンドライン・デベロッパツール: 実行しませんでした"
    fi
fi

# ---- 4. ユーザーの作業 ----
if want ext; then
    if run_step "PlatformIO IDE 拡張" "$CODE_BIN" --install-extension platformio.platformio-ide; then
        result "✔ PlatformIO IDE 拡張"
    else
        result "✗ PlatformIO IDE 拡張: 失敗"
    fi
fi

if want core; then
    if ! done_clt; then
        result "✗ PlatformIO Core: python3 がないので飛ばしました（先にコマンドライン・デベロッパツールを入れてください）"
    elif ask "PlatformIO の公式インストーラをダウンロードして実行します。\n\n$INSTALLER_URL\n\n入れる場所: $PIO_HOME\n（VS Code の拡張が初回に自動でやることと同じです）"; then
        if curl -fsSL "$INSTALLER_URL" -o "$TMP/get-platformio.py" 2>>"$LOG" &&
            run_step "PlatformIO Core" /usr/bin/python3 "$TMP/get-platformio.py"; then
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
    elif ask "platformio.ini に書かれた ESP32 用のツールとライブラリをダウンロードします。\n（数百 MB、数分〜十数分かかります。ビルドや書き込みはしません）\n\n処理中はターミナルに進捗バーと経過時間が出ます。"; then
        if run_step "ESP32 ツールとライブラリ" "$PIO_BIN" pkg install -d "$PROJECT"; then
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
    elif run_step "meridian-helper:// の登録" "$PIO_PY" "$HELPER" --register; then
        result "✔ meridian-helper:// を登録（~/Applications/Meridian Editor Helper.app。フォルダを移動したら登録し直してください）"
    else
        result "✗ meridian-helper:// の登録: 失敗"
    fi
fi

# ---- 5. 管理者の作業（ファイアウォール） ----
if want firewall; then
    FW_PATHS="$(pio_fw_paths)"
    if [ -z "$FW_PATHS" ]; then
        result "✗ ファイアウォール: PlatformIO の Python が見つからないので飛ばしました"
    elif ask "macOS のファイアウォールが有効です。\nコンソールがボードからのデータ（UDP）を受け取れるように、次のプログラムの受信を許可します。\n\n$FW_PATHS\n\nこのあとパスワードを聞かれます。"; then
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
                result "✔ ファイアウォール: PlatformIO の Python の受信を許可"
            else
                result "✗ ファイアウォール: 許可を確認できませんでした: ${fw_blocked}（システム設定 → ネットワーク → ファイアウォール → オプション で確認してください）"
            fi
        else
            log "osascript (終了コード $fw_rc): $fw_err"
            case "$fw_err" in
                *-128*) result "－ ファイアウォール: パスワード入力がキャンセルされました（初回に出る「受信を許可しますか？」で「許可」を押しても同じです）" ;;
                *)      result "✗ ファイアウォール: 失敗しました（${fw_err:-原因不明}。詳しくはログを確認）" ;;
            esac
        fi
    else
        result "－ ファイアウォール: 実行しませんでした"
    fi
fi
if fw_enabled && fw_blockall; then
    result "⚠ ファイアウォール:「外部からの接続をすべてブロック」がオンです。この設定ではプログラムごとの許可が効かず、コンソールはボードからのデータを受け取れません（システム設定 → ネットワーク → ファイアウォール → オプション でオフにしてください）"
fi

# ---- 6. まとめ ----
NOTES="・ESP32 をつないで、ターミナルで  ls /dev/cu.*  を実行すると、\n  /dev/cu.usbserial-… や /dev/cu.SLAB_USBtoUART などが出れば USB は使えます。\n  出ないときは、USB ケーブル（データ通信できるもの）と、USB シリアルのドライバ（CP210x / CH340）を確認してください。\n"
[ -z "$RESULTS" ] && RESULTS="（実行した作業はありません）"$'\n'
info "${RESULTS}\n${NOTES}\nログ: $LOG"

if want vscode; then
    open -a "Visual Studio Code" "$PROJECT" 2>>"$LOG" || "$CODE_BIN" "$PROJECT" >/dev/null 2>&1 &
    info "VS Code で Meridian_LITE_for_ESP32 を開きました。続けて画面で次を行ってください。\n\n1. 「このフォルダ内のファイルの作成者を信頼しますか？」と出たら「はい、作成者を信頼します」\n2. 左端のアリのアイコン → Project Tasks の読み込みが終わるのを待つ\n3. esp32dev → Custom → Open Config Editor（または Open Console）"
fi

log "===== セットアップ終了 ====="
