@echo off
setlocal
rem Single-file Meridian_LITE Windows setup. Keep this BAT in the project root.
set "_SELF=%~f0"
set "_TEMPPS=%~dp0.setup_windows_%RANDOM%_%RANDOM%.ps1"
powershell.exe -NoProfile -ExecutionPolicy Bypass -Command "$s=[IO.File]::ReadAllText($env:_SELF); $m='#==BEGIN_'+'PS1=='; $i=$s.LastIndexOf($m); if($i -lt 0){exit 2}; $payload=$s.Substring($i+$m.Length).TrimStart([char]13,[char]10); [IO.File]::WriteAllText($env:_TEMPPS,$payload,(New-Object Text.UTF8Encoding($true)))"
if errorlevel 1 (
  echo Failed to unpack PowerShell payload.
  pause
  exit /b 1
)
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%_TEMPPS%"
set "_RC=%ERRORLEVEL%"
del /q "%_TEMPPS%" >nul 2>&1
echo.
pause
exit /b %_RC%
#==BEGIN_PS1==
# Meridian_LITE セットアップ（Windows 10 / 11 用）
#
#  使い方: 同じフォルダの setup_windows.bat をダブルクリック
#  - 最初に表示する言語（日本語 / English）を選びます
#  - 何をするかをチェックリストで選び、大事なところでは確認のダイアログを出します
#  - 済んでいる作業は「［済］」と表示され、最初はチェックが外れています（何度実行しても安全）
#  - 管理者権限が必要な作業（ファイアウォール）だけ、Windows の確認画面（UAC）が出ます
#  - ログ: このファイルと同じフォルダの setup_windows.log
#  ※ Windows PowerShell 5.1 で動くように書いています（このファイルは BOM なしの UTF-8・改行 CRLF で保存すること。
#    BOM があると cmd が 1 行目の @echo off を読めません。PowerShell の部分は展開するときに BOM 付きで書き出します）

$ErrorActionPreference = 'Continue'
Add-Type -AssemblyName System.Windows.Forms, System.Drawing
[System.Windows.Forms.Application]::EnableVisualStyles()
[Console]::OutputEncoding = [System.Text.Encoding]::UTF8
$env:PYTHONIOENCODING = 'utf-8'

$ScriptDir    = $PSScriptRoot
$Project      = Join-Path $ScriptDir 'Meridian_LITE_for_ESP32'
$Helper       = Join-Path $Project 'tools\editor_helper.py'
$EnvFile      = Join-Path $ScriptDir '.env'
$Log          = Join-Path $ScriptDir 'setup_windows.log'
$InstallerUrl = 'https://raw.githubusercontent.com/platformio/platformio-core-installer/master/get-platformio.py'
$UdpPort      = 22222
$RuleName     = 'Meridian console (UDP 22222)'
$SafeCoreDir  = 'C:\.platformio'
# Valkey of Meridian_console.py (same server: REDIS_PORT, _VALKEY_DEFAULT_KEYS). Windows uses Garnet (Valkey compatible)
$ValkeyPort   = 6379
$ValkeyKeys   = @('merikey_psclon_sub', 'merikey_psclon_pub')
$GarnetId     = 'Microsoft.Garnet.DN8'   # winget package (runs on .NET 10 despite the name)
$Results      = New-Object System.Collections.Generic.List[string]

# ---- 表示する言語 ----
# Asks for the language: 'ja', 'en', or $null when the window is closed. The first button is the language of Windows
function Select-Language {
    $form = New-Object System.Windows.Forms.Form
    $form.Text = 'Meridian_LITE Setup'
    $form.ClientSize = New-Object System.Drawing.Size(360, 130)
    $form.StartPosition = 'CenterScreen'
    $form.FormBorderStyle = 'FixedDialog'
    $form.MaximizeBox = $false; $form.MinimizeBox = $false
    $form.TopMost = $true
    $form.Font = New-Object System.Drawing.Font('Yu Gothic UI', 10)

    $label = New-Object System.Windows.Forms.Label
    $label.Text = "表示する言語を選んでください。`nSelect a language."
    $label.Location = New-Object System.Drawing.Point(16, 14)
    $label.Size = New-Object System.Drawing.Size(328, 48)

    $ja = New-Object System.Windows.Forms.Button
    $ja.Text = '日本語'; $ja.DialogResult = 'Yes'
    $en = New-Object System.Windows.Forms.Button
    $en.Text = 'English'; $en.DialogResult = 'No'
    $first, $second = if ((Get-UICulture).Name -like 'ja*') { $ja, $en } else { $en, $ja }
    $first.Location  = New-Object System.Drawing.Point(16, 78);  $first.TabIndex = 0
    $second.Location = New-Object System.Drawing.Point(188, 78); $second.TabIndex = 1
    foreach ($b in @($first, $second)) { $b.Size = New-Object System.Drawing.Size(156, 36); $form.Controls.Add($b) }
    $form.Controls.Add($label)
    $form.AcceptButton = $first
    switch ([string]$form.ShowDialog()) { 'Yes' { return 'ja' } 'No' { return 'en' } default { return $null } }
}
# L 'Japanese' 'English' -> the text of the selected language
function L([string]$Ja, [string]$En) { if ($UiLang -eq 'ja') { $Ja } else { $En } }

$UiLang = Select-Language
if (-not $UiLang) { exit 0 }
$Title = L 'Meridian_LITE セットアップ' 'Meridian_LITE Setup'

# ---- 小さな道具 ----
function Write-Log([string]$Msg) {
    $line = '{0} {1}' -f (Get-Date -Format 'yyyy-MM-dd HH:mm:ss'), $Msg
    Write-Host $line
    Add-Content -Path $Log -Value $line -Encoding UTF8
}
function Add-Result([string]$Msg) { $Results.Add($Msg); Write-Log $Msg }
function New-TopForm { $f = New-Object System.Windows.Forms.Form; $f.TopMost = $true; return $f }
function Ask([string]$Text) {
    $r = [System.Windows.Forms.MessageBox]::Show((New-TopForm), $Text, $Title, 'OKCancel', 'Question')
    return ($r -eq 'OK')
}
function Info([string]$Text) {
    [void][System.Windows.Forms.MessageBox]::Show((New-TopForm), $Text, $Title, 'OK', 'Information')
}

# コマンドを実行し、出力をコンソールとログの両方へ。終了コードを返す
function Invoke-Step([string]$Text, [string]$Exe, [string[]]$ArgList) {
    Write-Log "RUN: $Exe $($ArgList -join ' ')"
    Write-Host "---- $Text ----" -ForegroundColor Cyan
    $stdout = Join-Path ([IO.Path]::GetTempPath()) ("meridian_out_" + [guid]::NewGuid().ToString('N') + '.log')
    $stderr = Join-Path ([IO.Path]::GetTempPath()) ("meridian_err_" + [guid]::NewGuid().ToString('N') + '.log')
    $watch = [Diagnostics.Stopwatch]::StartNew()
    $rc = 1
    try {
        # Start-Process accepts a single command-line argument string on Windows PowerShell 5.1.
        $quoted = @($ArgList | ForEach-Object {
            $v = [string]$_
            if ($v -match '[\s"]') { '"' + ($v -replace '"', '\"') + '"' } else { $v }
        }) -join ' '
        $proc = Start-Process -FilePath $Exe -ArgumentList $quoted -PassThru `
            -RedirectStandardOutput $stdout -RedirectStandardError $stderr -WindowStyle Hidden
        # Windows PowerShell 5.1: read the handle now, or ExitCode is empty after the process exits
        $null = $proc.Handle
        # The percentage is unknown, so a block moves back and forth to show that the step is still running
        $frame = 0
        $width = 24; $block = 6; $span = $width - $block
        while (-not $proc.HasExited) {
            $elapsed = [int]$watch.Elapsed.TotalSeconds
            $pos = $frame % (2 * $span)
            if ($pos -gt $span) { $pos = 2 * $span - $pos }
            $bar = ('-' * $pos) + ('#' * $block) + ('-' * ($span - $pos))
            Write-Progress -Id 1 -Activity (L "セットアップ中: $Text" "Setting up: $Text") `
                -Status ((L "[{0}] 処理中  経過 {1:00}:{2:00}  （完了率は取得できません）" "[{0}] Working  Elapsed {1:00}:{2:00}  (percentage not available)") -f $bar, [int][math]::Floor($elapsed / 60), ($elapsed % 60)) `
                -PercentComplete -1
            Start-Sleep -Milliseconds 300
            $proc.Refresh()
            $frame++
        }
        $proc.WaitForExit()
        $rc = $proc.ExitCode
    } catch {
        Write-Log "ERROR: $($_.Exception.Message)"
    } finally {
        $watch.Stop()
        Write-Progress -Id 1 -Activity (L "セットアップ中: $Text" "Setting up: $Text") -Completed
        foreach ($path in @($stdout, $stderr)) {
            if (Test-Path $path) {
                Get-Content -Path $path -Encoding UTF8 -ErrorAction SilentlyContinue | ForEach-Object {
                    Write-Host $_
                    Add-Content -Path $Log -Value $_ -Encoding UTF8
                }
                Remove-Item -Path $path -Force -ErrorAction SilentlyContinue
            }
        }
        Write-Log ((L "{0}: {1} (経過 {2:n1} 秒 / 終了コード {3})" "{0}: {1} ({2:n1} s / exit code {3})") -f $(if ($rc -eq 0) {'DONE'} else {'FAILED'}), $Text, $watch.Elapsed.TotalSeconds, $rc)
    }
    return $rc
}

# ---- 場所を探す ----
function Read-EnvCoreDir {
    if (-not (Test-Path $EnvFile)) { return $null }
    foreach ($line in Get-Content $EnvFile -Encoding UTF8) {
        if ($line -match '^\s*PLATFORMIO_CORE_DIR\s*=\s*(.+?)\s*$') { return $Matches[1].Trim('"', "'") }
    }
    return $null
}
function Get-PioHome {
    # editor_helper.py と同じ順: .env → 環境変数 → 既定の場所
    $v = Read-EnvCoreDir
    if (-not $v) { $v = [Environment]::GetEnvironmentVariable('PLATFORMIO_CORE_DIR', 'User') }
    if (-not $v) { $v = $env:PLATFORMIO_CORE_DIR }
    if (-not $v) { $v = Join-Path $env:USERPROFILE '.platformio' }
    return $v
}
function Get-PioPy  { Join-Path (Get-PioHome) 'penv\Scripts\python.exe' }
function Get-PioExe { Join-Path (Get-PioHome) 'penv\Scripts\pio.exe' }

function Find-Code {
    $c = Get-Command code.cmd -ErrorAction SilentlyContinue
    if ($c) { return $c.Source }
    foreach ($p in @("$env:LOCALAPPDATA\Programs\Microsoft VS Code\bin\code.cmd",
                     "$env:ProgramFiles\Microsoft VS Code\bin\code.cmd")) {
        if (Test-Path $p) { return $p }
    }
    return $null
}
function Find-Python {
    # Microsoft Store を開くだけの偽物（WindowsApps）は使わない
    $py = Get-Command py.exe -ErrorAction SilentlyContinue
    if ($py) {
        $exe = & $py.Source -3 -c 'import sys; print(sys.executable)' 2>$null
        if ($LASTEXITCODE -eq 0 -and $exe -and (Test-Path $exe)) { return $exe }
    }
    foreach ($c in @(Get-Command python.exe -All -ErrorAction SilentlyContinue)) {
        if ($c.Source -notlike '*\WindowsApps\*') { return $c.Source }
    }
    $found = Get-ChildItem "$env:LOCALAPPDATA\Programs\Python\Python3*\python.exe" -ErrorAction SilentlyContinue |
        Sort-Object FullName -Descending | Select-Object -First 1
    if ($found) { return $found.FullName }
    return $null
}

# ---- いまの状態を調べる（数秒〜十数秒かかることがあるので進捗バーを出す） ----
function Show-Check([string]$Status, [int]$Percent) {
    Write-Progress -Id 2 -Activity (L 'いまの状態を調べています' 'Checking the current state') -Status $Status -PercentComplete $Percent
}
Show-Check (L 'VS Code と Python を探しています' 'Looking for VS Code and Python') 0
$HasWinget = [bool](Get-Command winget.exe -ErrorAction SilentlyContinue)
$CodeCmd   = Find-Code
$PythonExe = Find-Python
$BadPath   = $env:USERPROFILE -match '[^\x21-\x7E]'   # 日本語や空白を含むユーザーフォルダ

function Test-Ext      { $CodeCmd -and ((& $CodeCmd --list-extensions 2>$null) -contains 'platformio.platformio-ide') }
function Test-Core     { (Test-Path (Get-PioPy)) -and (Test-Path (Get-PioExe)) }
function Test-Pkgs     { (Test-Path (Join-Path (Get-PioHome) 'platforms\espressif32*')) -and (Test-Path (Join-Path $Project '.pio\libdeps')) }
function Test-CorePath { [bool](Read-EnvCoreDir) -or [bool][Environment]::GetEnvironmentVariable('PLATFORMIO_CORE_DIR', 'User') }
function Test-Register {
    $v = (Get-ItemProperty 'HKCU:\Software\Classes\meridian-helper\shell\open\command' -ErrorAction SilentlyContinue).'(default)'
    return ($v -and $v.Contains($Helper))
}
# python.exe / pythonw.exe of PlatformIO: the venv launcher (penv\Scripts) and the base Python it starts,
# which is the process that actually opens the UDP socket
function Get-PioPythons {
    $py = Get-PioPy
    if (-not (Test-Path $py)) { return @() }
    $exes = @(& $py -c 'import sys; print(sys.executable); print(getattr(sys, ''_base_executable'', sys.executable))' 2>$null)
    $list = foreach ($exe in $exes) {
        foreach ($name in @('python.exe', 'pythonw.exe')) {
            $p = Join-Path (Split-Path $exe) $name
            if (Test-Path $p) { (Resolve-Path $p).Path }
        }
    }
    if (-not $list) { return @() }
    return @($list | Sort-Object -Unique)
}
# Enabled inbound "block" rules for the Python of PlatformIO. Windows makes them when "Cancel" is pressed in the
# "Allow access?" dialog of Windows Defender Firewall; a block rule wins over the allow rule of the port
function Get-BlockRules {
    $exes = @(Get-PioPythons)
    if ($exes.Count -eq 0) { return @() }
    $filters = @(Get-NetFirewallApplicationFilter -All -ErrorAction SilentlyContinue |
        Where-Object { $exes -contains [Environment]::ExpandEnvironmentVariables($_.Program) })
    if ($filters.Count -eq 0) { return @() }
    return @($filters | Get-NetFirewallRule -ErrorAction SilentlyContinue |
        Where-Object { $_.Direction -eq 'Inbound' -and $_.Action -eq 'Block' -and $_.Enabled -eq 'True' })
}
function Test-Firewall {
    ([bool](Get-NetFirewallRule -DisplayName $RuleName -ErrorAction SilentlyContinue)) -and (@(Get-BlockRules).Count -eq 0)
}
# Garnet (Valkey for Windows): GarnetServer.exe on PATH, else in the winget package folder
# (PATH of this window is not updated right after winget installs it)
function Find-Garnet {
    $c = Get-Command GarnetServer.exe -ErrorAction SilentlyContinue
    if ($c) { return $c.Source }
    foreach ($root in @("$env:LOCALAPPDATA\Microsoft\WinGet\Packages", "$env:ProgramFiles\WinGet\Packages")) {
        $found = Get-ChildItem -Path (Join-Path $root "$GarnetId`_*\*\GarnetServer.exe") -ErrorAction SilentlyContinue |
            Sort-Object FullName -Descending | Select-Object -First 1
        if ($found) { return $found.FullName }
    }
    return $null
}
# A server answers on the Valkey port (same check as the status of Meridian_console.py)
function Test-Garnet {
    $tcp = New-Object Net.Sockets.TcpClient
    try { return $tcp.ConnectAsync('127.0.0.1', $ValkeyPort).Wait(300) } catch { return $false } finally { $tcp.Close() }
}
# Sends one command (RESP) to the server and returns the first reply line (e.g. ":0")
function Invoke-Resp([string[]]$Words) {
    $tcp = New-Object Net.Sockets.TcpClient('127.0.0.1', $ValkeyPort)
    try {
        $stream = $tcp.GetStream()
        $stream.ReadTimeout = 3000
        $req = "*$($Words.Count)`r`n" + (($Words | ForEach-Object { "`$$([Text.Encoding]::UTF8.GetByteCount($_))`r`n$_`r`n" }) -join '')
        $bytes = [Text.Encoding]::UTF8.GetBytes($req)
        $stream.Write($bytes, 0, $bytes.Length)
        return (New-Object IO.StreamReader($stream)).ReadLine()
    } finally { $tcp.Close() }
}
# Start Garnet like the [Start Valkey] button of Meridian_console.py (memory only, this PC only). It runs until
# the PC restarts or the [Shutdown] button. Already running: not started again. Then creates the keys of the console
# (hash of 90 zeros) that do not exist yet. Returns an error text, or $null
function Start-Garnet([string]$Exe) {
    if (Test-Garnet) { Write-Log (L "Valkey/Garnet はすでに動いています（ポート $ValkeyPort）" "Valkey/Garnet is already running (port $ValkeyPort)") }
    else {
        Write-Log "RUN: $Exe --port $ValkeyPort --bind 127.0.0.1"
        Start-Process -FilePath $Exe -ArgumentList "--port $ValkeyPort --bind 127.0.0.1" -WindowStyle Hidden | Out-Null
        $watch = [Diagnostics.Stopwatch]::StartNew()
        while (-not (Test-Garnet)) {
            if ($watch.Elapsed.TotalSeconds -gt 15) { return L 'Garnet が 15 秒たっても応答しません' 'Garnet did not respond within 15 seconds' }
            Start-Sleep -Milliseconds 200
        }
        Write-Log (L "Garnet を起動しました（ポート $ValkeyPort）" "Garnet started (port $ValkeyPort)")
    }
    $fields = @(0..89 | ForEach-Object { "$_"; '0' })
    foreach ($key in $ValkeyKeys) {
        try {
            if ((Invoke-Resp @('EXISTS', $key)) -eq ':0') {
                $r = Invoke-Resp (@('HSET', $key) + $fields)
                if ($r -notlike ':*') { return L "キー $key を作れませんでした（$r）" "Could not create the key $key ($r)" }
            }
            Write-Log (L "キーの準備ができました: $key" "Key ready: $key")
        } catch { return L "キー $key を作れませんでした（$($_.Exception.Message)）" "Could not create the key $key ($($_.Exception.Message))" }
    }
    return $null
}
function Test-Browser {
    $id = (Get-ItemProperty 'HKCU:\Software\Microsoft\Windows\Shell\Associations\UrlAssociations\https\UserChoice' -ErrorAction SilentlyContinue).ProgId
    return ($id -match '^(ChromeHTML|MSEdgeHTM)')
}

if (-not (Test-Path (Join-Path $Project 'platformio.ini')) -or -not (Test-Path $Helper)) {
    Write-Progress -Id 2 -Activity (L 'いまの状態を調べています' 'Checking the current state') -Completed
    Info (L "Meridian_LITE_for_ESP32 フォルダが見つかりません。`n`nこのスクリプトは meridian_config_editor.html と同じフォルダに置いて実行してください。`n`n探した場所: $Project" "The Meridian_LITE_for_ESP32 folder was not found.`n`nPut this script in the same folder as meridian_config_editor.html and run it there.`n`nSearched: $Project")
    exit 1
}

Show-Check (L 'USB シリアルの機器を調べています' 'Checking USB serial devices') 20
Write-Log "===== $(L 'セットアップ開始' 'Setup started') ($((Get-CimInstance Win32_OperatingSystem).Caption)) ====="

# ---- 1. USB シリアルのドライバの確認（つないでいるときだけ分かる） ----
$badUsb = @(Get-CimInstance Win32_PnPEntity -ErrorAction SilentlyContinue |
    Where-Object { $_.DeviceID -match 'VID_(10C4|1A86)' -and $_.ConfigManagerErrorCode -ne 0 })
if ($badUsb.Count -gt 0) {
    Write-Progress -Id 2 -Activity (L 'いまの状態を調べています' 'Checking the current state') -Completed
    $usbList = $badUsb | ForEach-Object { "$(L '・' '- ')$($_.Name)" } | Out-String
    Info ((L ("USB シリアルの機器がつながっていますが、ドライバが入っていないようです。`n`n" + $usbList +
              "`n次からドライバを入れてください（ボードのチップに合うほう）。`n") `
             ("A USB serial device is connected, but its driver does not seem to be installed.`n`n" + $usbList +
              "`nInstall the driver that matches the chip of your board.`n")) +
          "$(L '・' '- ')CP210x: https://www.silabs.com/developer-tools/usb-to-uart-bridge-vcp-drivers`n" +
          "$(L '・' '- ')CH340: https://www.wch-ic.com/downloads/CH341SER_EXE.html")
}

# ---- 2. やることを選ぶ ----
$Tasks = New-Object System.Collections.Generic.List[object]
function Add-Task([string]$Id, [string]$Text, [bool]$Done, [bool]$Default = $true) {
    $Tasks.Add([pscustomobject]@{ Id = $Id; Text = $Text; Done = $Done; Default = $Default })
}

if (-not $CodeCmd -and $HasWinget)   { Add-Task 'vscodeinst' (L 'VS Code を入れる（winget）' 'Install VS Code (winget)') $false }
if (-not $PythonExe -and $HasWinget) { Add-Task 'python' (L 'Python 3 を入れる（winget。PlatformIO のインストールに必要）' 'Install Python 3 (winget, needed to install PlatformIO)') (Test-Core) }
if ($BadPath) {
    Add-Task 'corepath' (L "PlatformIO の場所を $SafeCoreDir にする（ユーザー名に日本語・空白があるため）" "Put PlatformIO in $SafeCoreDir (the user name has a space or non-English characters)") (Test-CorePath)
}
Show-Check (L 'VS Code の拡張を調べています' 'Checking the VS Code extensions') 40
if ($CodeCmd -or $HasWinget) { Add-Task 'ext' (L 'VS Code に PlatformIO IDE 拡張を入れる' 'Install the PlatformIO IDE extension in VS Code') (Test-Ext) }
Show-Check (L 'PlatformIO を調べています' 'Checking PlatformIO') 60
Add-Task 'core'     (L 'PlatformIO Core を入れる' 'Install PlatformIO Core')                                       (Test-Core)
Add-Task 'pkgs'     (L 'ESP32 のツールとライブラリを先にダウンロード（数分〜十数分）' 'Download the ESP32 tools and libraries now (takes several minutes or more)')   (Test-Pkgs)
Add-Task 'register' (L 'meridian-helper:// を登録（HTML を直接開いても動くように）' 'Register meridian-helper:// (so the HTML files work when opened directly)')     (Test-Register)
Show-Check (L 'ファイアウォールと既定のブラウザを調べています' 'Checking the firewall and the default browser') 80
Add-Task 'firewall' (L "ファイアウォールで UDP $UdpPort を許可（コンソール用）【管理者】" "Allow UDP $UdpPort in the firewall (for the console) [admin]") (Test-Firewall)
Add-Task 'browser'  (L '既定のブラウザを Chrome か Edge にする（設定画面を開きます）' 'Make Chrome or Edge the default browser (opens the Settings app)')    (Test-Browser)
$garnetText = if (Find-Garnet) { (L 'Garnet を起動する' 'Start Garnet') } else { (L 'Garnet を入れて起動する（winget）' 'Install and start Garnet (winget)') }
Add-Task 'garnet' ($garnetText + (L '（Meridian_console.py の Valkey 用。必要なときだけ）' ' (for Valkey of Meridian_console.py, only if needed)')) (Test-Garnet) $false
if ($CodeCmd -or $HasWinget) { Add-Task 'vscode' (L '最後に VS Code でプロジェクトを開く' 'Open the project in VS Code at the end') $false }
Write-Progress -Id 2 -Activity (L 'いまの状態を調べています' 'Checking the current state') -Completed

function Show-Checklist {
    $form = New-Object System.Windows.Forms.Form
    $form.Text = $Title
    $form.Size = New-Object System.Drawing.Size(780, 500)
    $form.StartPosition = 'CenterScreen'
    $form.TopMost = $true
    $form.Font = New-Object System.Drawing.Font('Yu Gothic UI', 10)

    $list = New-Object System.Windows.Forms.CheckedListBox
    $list.Dock = 'Fill'
    $list.CheckOnClick = $true
    foreach ($t in $Tasks) {
        $prefix = if ($t.Done) { L '［済］' '[Done]' } else { L '［未］' '[To do]' }
        $i = $list.Items.Add("$prefix $($t.Text)")
        if (-not $t.Done -and $t.Default) { $list.SetItemChecked($i, $true) }
    }

    $label = New-Object System.Windows.Forms.Label
    $label.Text = L "実行する作業にチェックを入れてください。「［済］」は終わっている作業です。`n【管理者】の作業は、Windows の確認画面（UAC）が出ます。" "Check the tasks to run. [Done] marks tasks that are already finished.`nWindows shows a confirmation screen (UAC) for [admin] tasks."
    $label.Dock = 'Top'
    $label.Height = 56
    $label.Padding = New-Object System.Windows.Forms.Padding(8)

    $panel = New-Object System.Windows.Forms.FlowLayoutPanel
    $panel.Dock = 'Bottom'
    $panel.Height = 48
    $panel.FlowDirection = 'RightToLeft'
    $cancel = New-Object System.Windows.Forms.Button
    $cancel.Text = L 'やめる' 'Cancel'; $cancel.DialogResult = 'Cancel'; $cancel.AutoSize = $true
    $ok = New-Object System.Windows.Forms.Button
    $ok.Text = L '実行' 'Run'; $ok.DialogResult = 'OK'; $ok.AutoSize = $true
    $panel.Controls.Add($cancel); $panel.Controls.Add($ok)
    $form.AcceptButton = $ok; $form.CancelButton = $cancel

    $form.Controls.Add($list); $form.Controls.Add($panel); $form.Controls.Add($label)
    if ($form.ShowDialog() -ne 'OK') { return $null }
    $chosen = @()
    for ($i = 0; $i -lt $Tasks.Count; $i++) { if ($list.GetItemChecked($i)) { $chosen += $Tasks[$i].Id } }
    return ,$chosen
}

$Choice = Show-Checklist
if ($null -eq $Choice) { Write-Log (L 'キャンセルされました' 'Canceled'); exit 0 }
function Want([string]$Id) { $Choice -contains $Id }
Write-Log "$(L '選択' 'Selected'): $($Choice -join ' ')"

$Tmp = Join-Path ([IO.Path]::GetTempPath()) ("meridian_setup_" + [guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $Tmp | Out-Null

try {
    # ---- 3. winget で足りないアプリを入れる ----
    $wingetOpts = @('--exact', '--scope', 'user', '--accept-package-agreements', '--accept-source-agreements')
    if (Want 'vscodeinst') {
        if (Ask (L "winget で VS Code（Microsoft.VisualStudioCode）を入れます。よろしいですか？" "This installs VS Code (Microsoft.VisualStudioCode) with winget. Continue?")) {
            $rc = Invoke-Step 'VS Code' 'winget.exe' (@('install', '--id', 'Microsoft.VisualStudioCode') + $wingetOpts)
            $CodeCmd = Find-Code
            if ($CodeCmd) { Add-Result '✔ VS Code' } else { Add-Result (L "✗ VS Code: 失敗（終了コード $rc）" "✗ VS Code: failed (exit code $rc)") }
        } else { Add-Result (L '－ VS Code: 実行しませんでした' '- VS Code: not run') }
    }
    if (Want 'python') {
        if (Ask (L "winget で Python 3.12（Python.Python.3.12）を入れます。よろしいですか？" "This installs Python 3.12 (Python.Python.3.12) with winget. Continue?")) {
            $rc = Invoke-Step 'Python' 'winget.exe' (@('install', '--id', 'Python.Python.3.12') + $wingetOpts)
            $PythonExe = Find-Python
            if ($PythonExe) { Add-Result "✔ Python: $PythonExe" } else { Add-Result (L "✗ Python: 失敗（終了コード $rc）" "✗ Python: failed (exit code $rc)") }
        } else { Add-Result (L '－ Python: 実行しませんでした' '- Python: not run') }
    }

    # ---- 4. PlatformIO の場所（ユーザー名に日本語・空白があるとき） ----
    if (Want 'corepath') {
        $msgJa = "ユーザーフォルダ（$env:USERPROFILE）に日本語か空白が含まれています。`n" +
                 "このままだと ESP32 のビルドに失敗することがあるので、PlatformIO の場所を $SafeCoreDir にします。`n`n" +
                 "・ユーザー環境変数 PLATFORMIO_CORE_DIR = $SafeCoreDir`n" +
                 "・.env（エディタ用、このフォルダ）にも同じ値を書く`n`n" +
                 "すでに $env:USERPROFILE\.platformio に入っている PlatformIO は使われなくなり、入れ直しになります。`n" +
                 "設定後は VS Code を一度閉じて開き直してください。"
        $msgEn = "The user folder ($env:USERPROFILE) contains a space or non-English characters.`n" +
                 "This can make ESP32 builds fail, so PlatformIO is put in $SafeCoreDir.`n`n" +
                 "- User environment variable PLATFORMIO_CORE_DIR = $SafeCoreDir`n" +
                 "- The same value is written to .env (for the editor, in this folder)`n`n" +
                 "PlatformIO already installed in $env:USERPROFILE\.platformio is no longer used and must be installed again.`n" +
                 "After this, close VS Code and open it again."
        if (Ask (L $msgJa $msgEn)) {
            [Environment]::SetEnvironmentVariable('PLATFORMIO_CORE_DIR', $SafeCoreDir, 'User')
            $env:PLATFORMIO_CORE_DIR = $SafeCoreDir
            if (-not (Test-Path $EnvFile)) {
                $text = "# PC-specific paths for Meridian_LITE. Not shared (see .env.example)`nPLATFORMIO_CORE_DIR=$SafeCoreDir`n"
                [IO.File]::WriteAllText($EnvFile, $text, (New-Object System.Text.UTF8Encoding $false))
            }
            Add-Result (L "✔ PlatformIO の場所: $SafeCoreDir" "✔ PlatformIO location: $SafeCoreDir")
        } else { Add-Result (L '－ PlatformIO の場所: 変えませんでした' '- PlatformIO location: not changed') }
    }

    # ---- 5. PlatformIO ----
    if (Want 'ext') {
        if (-not $CodeCmd) { Add-Result (L '✗ PlatformIO IDE 拡張: VS Code がないので飛ばしました' '✗ PlatformIO IDE extension: skipped because VS Code is missing') }
        else {
            $rc = Invoke-Step (L 'PlatformIO IDE 拡張' 'PlatformIO IDE extension') $CodeCmd @('--install-extension', 'platformio.platformio-ide')
            if ($rc -eq 0) { Add-Result (L '✔ PlatformIO IDE 拡張' '✔ PlatformIO IDE extension') } else { Add-Result (L '✗ PlatformIO IDE 拡張: 失敗' '✗ PlatformIO IDE extension: failed') }
        }
    }

    if (Want 'core') {
        if (-not $PythonExe) { Add-Result (L '✗ PlatformIO Core: Python がないので飛ばしました' '✗ PlatformIO Core: skipped because Python is missing') }
        elseif (Ask (L "PlatformIO の公式インストーラをダウンロードして実行します。`n`n$InstallerUrl`n`n入れる場所: $(Get-PioHome)`n（VS Code の拡張が初回に自動でやることと同じです）" "This downloads and runs the official PlatformIO installer.`n`n$InstallerUrl`n`nInstall location: $(Get-PioHome)`n(The VS Code extension does the same thing automatically on first start)")) {
            $installer = Join-Path $Tmp 'get-platformio.py'
            try {
                [Net.ServicePointManager]::SecurityProtocol = [Net.SecurityProtocolType]::Tls12
                Invoke-WebRequest -Uri $InstallerUrl -OutFile $installer -UseBasicParsing
                $rc = Invoke-Step 'PlatformIO Core' $PythonExe @($installer)
                if ($rc -eq 0 -and (Test-Core)) { Add-Result '✔ PlatformIO Core' } else { Add-Result (L '✗ PlatformIO Core: 失敗（ログを確認）' '✗ PlatformIO Core: failed (check the log)') }
            } catch { Add-Result (L "✗ PlatformIO Core: ダウンロードできませんでした（$($_.Exception.Message)）" "✗ PlatformIO Core: download failed ($($_.Exception.Message))") }
        } else { Add-Result (L '－ PlatformIO Core: 実行しませんでした' '- PlatformIO Core: not run') }
    }

    if (Want 'pkgs') {
        if (-not (Test-Core)) { Add-Result (L '✗ ESP32 ツールのダウンロード: PlatformIO Core がないので飛ばしました' '✗ ESP32 tools download: skipped because PlatformIO Core is missing') }
        elseif (Ask (L "platformio.ini に書かれた ESP32 用のツールとライブラリをダウンロードします。`n（数百 MB、数分〜十数分かかります。ビルドや書き込みはしません）`n`n処理中はこの黒い画面に進捗バーと経過時間が出ます。詳しい実行ログは終了後に表示されます。" "This downloads the ESP32 tools and libraries listed in platformio.ini.`n(Several hundred MB; takes several minutes or more. Nothing is built or written to the board)`n`nA progress bar and the elapsed time are shown in the console window. The detailed output appears there when it is finished.")) {
            $rc = Invoke-Step (L 'ESP32 ツールとライブラリ' 'ESP32 tools and libraries') (Get-PioExe) @('pkg', 'install', '-d', $Project)
            if ($rc -eq 0) { Add-Result (L '✔ ESP32 ツールとライブラリ' '✔ ESP32 tools and libraries') } else { Add-Result (L '✗ ESP32 ツールのダウンロード: 失敗（ログを確認）' '✗ ESP32 tools download: failed (check the log)') }
        } else { Add-Result (L '－ ESP32 ツールのダウンロード: 実行しませんでした' '- ESP32 tools download: not run') }
    }

    if (Want 'register') {
        if (-not (Test-Core)) { Add-Result (L '✗ meridian-helper:// の登録: PlatformIO Core がないので飛ばしました（Build が動かなくなるため）' '✗ Register meridian-helper://: skipped because PlatformIO Core is missing (Build would not work)') }
        else {
            $rc = Invoke-Step (L 'meridian-helper:// の登録' 'Register meridian-helper://') (Get-PioPy) @($Helper, '--register')
            if ($rc -eq 0) { Add-Result (L '✔ meridian-helper:// を登録（フォルダを移動したら登録し直してください）' '✔ meridian-helper:// registered. Register it again if you move the folder') }
            else { Add-Result (L '✗ meridian-helper:// の登録: 失敗' '✗ Register meridian-helper://: failed') }
        }
    }

    if (Want 'garnet') {
        $garnetExe = Find-Garnet
        if (-not $garnetExe) {
            if (-not $HasWinget) { Add-Result (L "✗ Garnet: winget がないので入れられませんでした（https://github.com/microsoft/garnet を参照）" "✗ Garnet: not installed because winget is missing (see https://github.com/microsoft/garnet)") }
            elseif (Ask (L "winget で Garnet（$GarnetId）を入れます。Windows では Valkey の代わりに、Valkey と同じように使える Garnet を使います。`n`n必要な .NET 10 ランタイムなども一緒に入ります（Windows の確認画面（UAC）が出たら「はい」を押してください）。`n入れたあと、Meridian_console.py と同じ設定で起動します。" "This installs Garnet ($GarnetId) with winget. Windows uses Garnet in place of Valkey; it works the same way.`n`nThe .NET 10 runtime and other required parts are installed with it (press Yes if the Windows confirmation screen (UAC) appears).`nGarnet is then started with the same settings as Meridian_console.py.")) {
                $rc = Invoke-Step (L 'Garnet のインストール' 'Install Garnet') 'winget.exe' (@('install', '--id', $GarnetId) + $wingetOpts)
                $garnetExe = Find-Garnet
                if (-not $garnetExe) { Add-Result (L "✗ Garnet: インストールに失敗（終了コード $rc。ログを確認）" "✗ Garnet: installation failed (exit code $rc; check the log)") }
            } else { Add-Result (L '－ Garnet: 実行しませんでした' '- Garnet: not run') }
        }
        if ($garnetExe) {
            $err = Start-Garnet $garnetExe
            if ($err) { Add-Result "✗ Garnet: $err" }
            else { Add-Result (L "✔ Garnet: 起動しました（ポート $ValkeyPort、このパソコンからだけ。キー: $($ValkeyKeys -join ', ')）。パソコンを再起動すると止まります" "✔ Garnet: started (port $ValkeyPort, this computer only, keys: $($ValkeyKeys -join ', ')). It stops when the computer restarts") }
        }
    }

    # ---- 6. 管理者の作業（ファイアウォール） ----
    if (Want 'firewall') {
        # Block rules for the Python of PlatformIO are removed in the same admin step, only if the user agrees
        $blocks = @(Get-BlockRules)
        $removeBlocks = $false
        if ($blocks.Count -gt 0) {
            $blocks | ForEach-Object { Write-Log "$(L 'ブロックの規則' 'Block rule'): $($_.DisplayName) ($($_.Name))" }
            $list = ($blocks | ForEach-Object { "$(L '・' '- ')$($_.DisplayName)" } | Sort-Object -Unique) -join "`n"
            $blockJa = "PlatformIO の Python の受信を「ブロック」する規則があります（Windows の「アクセスを許可しますか？」で「キャンセル」を押すと作られます）。`n" +
                "ブロックの規則は許可の規則より優先されるので、このままではコンソールがボードからのデータを受け取れません。`n`n" +
                "$list`n対象: $((Get-PioPythons) -join ', ')`n`nこのあとの管理者の作業で、この規則も削除しますか？"
            $blockEn = "There are firewall rules that BLOCK incoming data for the Python of PlatformIO (Windows makes them when Cancel is pressed in the dialog that asks whether to allow access).`n" +
                "Block rules win over allow rules, so the console cannot receive data from the board as it is.`n`n" +
                "$list`nPrograms: $((Get-PioPythons) -join ', ')`n`nAlso remove these rules in the administrator step that follows?"
            $removeBlocks = Ask (L $blockJa $blockEn)
        }
        $askText = L "Windows のファイアウォールに、次の受信の規則を追加します（もうあるときは追加しません）。`n`n・名前: $RuleName`n・UDP $UdpPort（ボードからコンソールへのデータ）`n・同じネットワーク（LocalSubnet）からだけ`n" `
                     "This adds the following inbound rule to the Windows firewall (not added again if it exists).`n`n- Name: $RuleName`n- UDP $UdpPort (data from the board to the console)`n- Only from the same network (LocalSubnet)`n"
        if ($removeBlocks) { $askText += L "`nPython をブロックする規則（$($blocks.Count) 個）も削除します。`n" "`nThe rules that block Python ($($blocks.Count)) are removed as well.`n" }
        if (Ask ($askText + (L "`nこのあと Windows の確認画面（UAC）が出るので「はい」を押してください。" "`nPress Yes in the Windows confirmation screen (UAC) that appears next."))) {
            $adminPs1 = Join-Path $Tmp 'firewall.ps1'
            $adminLog = Join-Path $Tmp 'firewall.log'
            $blockNames = Join-Path $Tmp 'firewall_block.txt'  # rule names (unique ids) to remove, one per line
            if ($removeBlocks) { $blocks | ForEach-Object { $_.Name } | Set-Content -Path $blockNames -Encoding UTF8 }
            @"
try {
    if (Test-Path '$blockNames') {
        Get-Content '$blockNames' -Encoding UTF8 | ForEach-Object {
            # -Name takes wildcards: the name of a rule made by Windows contains the program path, which may have [ ]
            Remove-NetFirewallRule -Name ([WildcardPattern]::Escape(`$_)) -ErrorAction Stop
            "Removed block rule: `$_" | Out-File '$adminLog' -Append
        }
    }
    if (-not (Get-NetFirewallRule -DisplayName '$RuleName' -ErrorAction SilentlyContinue)) {
        New-NetFirewallRule -DisplayName '$RuleName' -Direction Inbound -Protocol UDP -LocalPort $UdpPort ``
            -Action Allow -RemoteAddress LocalSubnet -Profile Any -ErrorAction Stop | Out-String | Out-File '$adminLog' -Append
    }
    exit 0
} catch { `$_ | Out-String | Out-File '$adminLog' -Append; exit 1 }
"@ | Set-Content -Path $adminPs1 -Encoding UTF8
            try {
                $p = Start-Process powershell.exe -Verb RunAs -Wait -PassThru -WindowStyle Hidden `
                    -ArgumentList @('-NoProfile', '-ExecutionPolicy', 'Bypass', '-File', "`"$adminPs1`"")
                if (Test-Path $adminLog) { Get-Content $adminLog | ForEach-Object { Add-Content -Path $Log -Value $_ -Encoding UTF8 } }
                if ($p.ExitCode -eq 0 -and (Test-Firewall)) { Add-Result (L "✔ ファイアウォール: UDP $UdpPort を許可" "✔ Firewall: UDP $UdpPort allowed") }
                elseif ($p.ExitCode -eq 0 -and @(Get-BlockRules).Count -gt 0) {
                    Add-Result (L ("✗ ファイアウォール: UDP $UdpPort の許可はありますが、PlatformIO の Python をブロックする規則が残っています。" +
                        "コンソールはデータを受け取れません（このセットアップをもう一度実行して削除するか、" +
                        "「セキュリティが強化された Windows Defender ファイアウォール」→ 受信の規則 で、python の「ブロック」の規則を削除してください）") `
                        ("✗ Firewall: UDP $UdpPort is allowed, but rules that block the Python of PlatformIO remain. " +
                        "The console cannot receive data (run this setup again to remove them, or open " +
                        "Windows Defender Firewall with Advanced Security → Inbound Rules and delete the block rules of python)"))
                }
                else { Add-Result (L '✗ ファイアウォール: 失敗（ログを確認）' '✗ Firewall: failed (check the log)') }
            } catch { Add-Result (L '✗ ファイアウォール: キャンセルされました' '✗ Firewall: canceled') }
        } else { Add-Result (L '－ ファイアウォール: 実行しませんでした' '- Firewall: not run') }
    }

    # ---- 7. 既定のブラウザ（Windows では設定画面からしか変えられない） ----
    if (Want 'browser') {
        Start-Process 'ms-settings:defaultapps'
        Info (L "「既定のアプリ」の設定画面を開きました。`n`nGoogle Chrome（または Microsoft Edge）を選び、「既定値に設定」を押してください。`n（PlatformIO の Open Config Editor などは既定のブラウザで開きます。Firefox では保存と USB 書き込みが動きません）" "The Default apps page of the Settings app was opened.`n`nSelect Google Chrome (or Microsoft Edge) and press Set default.`n(Open Config Editor of PlatformIO and similar tasks open in the default browser. Saving and writing over USB do not work in Firefox)")
        Add-Result (L '… 既定のブラウザ: 設定画面を開きました' '… Default browser: the Settings app was opened')
    }
}
finally {
    Remove-Item -Recurse -Force $Tmp -ErrorAction SilentlyContinue
}

# ---- 8. まとめ ----
$ports = [System.IO.Ports.SerialPort]::GetPortNames()
$notes = if ($ports.Count -gt 0) { L "・いま使える COM ポート: $($ports -join ', ')" "- Available COM ports: $($ports -join ', ')" } else { L "・COM ポートが見つかりません（ESP32 をつないでいなければ問題ありません）" "- No COM port was found (this is fine if the ESP32 is not connected)" }
if (Want 'corepath') { $notes += L "`n・VS Code を開いていたら、一度閉じて開き直してください（PlatformIO の場所の変更を反映するため）。" "`n- If VS Code is open, close it and open it again (so that it uses the new location of PlatformIO)." }
if ($Results.Count -eq 0) { $Results.Add((L '（実行した作業はありません）' '(No tasks were run)')) }
Info (($Results -join "`n") + "`n`n$notes`n`n$(L 'ログ' 'Log'): $Log")

if (Want 'vscode') {
    $CodeCmd = Find-Code
    if ($CodeCmd) {
        Start-Process -FilePath $CodeCmd -ArgumentList "`"$Project`""
        Info (L "VS Code で Meridian_LITE_for_ESP32 を開きました。続けて画面で次を行ってください。`n`n1. 「このフォルダ内のファイルの作成者を信頼しますか？」と出たら「はい、作成者を信頼します」`n2. 左端のアリのアイコン → Project Tasks の読み込みが終わるのを待つ`n3. esp32dev → Custom → Open Config Editor（または Open Console）" "Meridian_LITE_for_ESP32 was opened in VS Code. Continue there as follows.`n`n1. If VS Code asks whether you trust the authors of the files in this folder, select: Yes, I trust the authors`n2. Click the ant icon on the left edge and wait until Project Tasks has loaded`n3. esp32dev → Custom → Open Config Editor (or Open Console)")
    }
}

Write-Log "===== $(L 'セットアップ終了' 'Setup finished') ====="
