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
$Title        = 'Meridian_LITE セットアップ'
$Results      = New-Object System.Collections.Generic.List[string]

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
            Write-Progress -Id 1 -Activity "セットアップ中: $Text" `
                -Status ("[{0}] 処理中  経過 {1:00}:{2:00}  （完了率は取得できません）" -f $bar, [int][math]::Floor($elapsed / 60), ($elapsed % 60)) `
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
        Write-Progress -Id 1 -Activity "セットアップ中: $Text" -Completed
        foreach ($path in @($stdout, $stderr)) {
            if (Test-Path $path) {
                Get-Content -Path $path -Encoding UTF8 -ErrorAction SilentlyContinue | ForEach-Object {
                    Write-Host $_
                    Add-Content -Path $Log -Value $_ -Encoding UTF8
                }
                Remove-Item -Path $path -Force -ErrorAction SilentlyContinue
            }
        }
        Write-Log ("{0}: {1} (経過 {2:n1} 秒 / 終了コード {3})" -f $(if ($rc -eq 0) {'DONE'} else {'FAILED'}), $Text, $watch.Elapsed.TotalSeconds, $rc)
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
    Write-Progress -Id 2 -Activity 'いまの状態を調べています' -Status $Status -PercentComplete $Percent
}
Show-Check 'VS Code と Python を探しています' 0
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
function Test-Browser {
    $id = (Get-ItemProperty 'HKCU:\Software\Microsoft\Windows\Shell\Associations\UrlAssociations\https\UserChoice' -ErrorAction SilentlyContinue).ProgId
    return ($id -match '^(ChromeHTML|MSEdgeHTM)')
}

if (-not (Test-Path (Join-Path $Project 'platformio.ini')) -or -not (Test-Path $Helper)) {
    Write-Progress -Id 2 -Activity 'いまの状態を調べています' -Completed
    Info "Meridian_LITE_for_ESP32 フォルダが見つかりません。`n`nこのスクリプトは meridian_config_editor.html と同じフォルダに置いて実行してください。`n`n探した場所: $Project"
    exit 1
}

Show-Check 'USB シリアルの機器を調べています' 20
Write-Log "===== セットアップ開始 ($((Get-CimInstance Win32_OperatingSystem).Caption)) ====="

# ---- 1. USB シリアルのドライバの確認（つないでいるときだけ分かる） ----
$badUsb = @(Get-CimInstance Win32_PnPEntity -ErrorAction SilentlyContinue |
    Where-Object { $_.DeviceID -match 'VID_(10C4|1A86)' -and $_.ConfigManagerErrorCode -ne 0 })
if ($badUsb.Count -gt 0) {
    Write-Progress -Id 2 -Activity 'いまの状態を調べています' -Completed
    Info ("USB シリアルの機器がつながっていますが、ドライバが入っていないようです。`n`n" +
          ($badUsb | ForEach-Object { "・$($_.Name)" } | Out-String) +
          "`n次からドライバを入れてください（ボードのチップに合うほう）。`n" +
          "・CP210x: https://www.silabs.com/developer-tools/usb-to-uart-bridge-vcp-drivers`n" +
          "・CH340: https://www.wch-ic.com/downloads/CH341SER_EXE.html")
}

# ---- 2. やることを選ぶ ----
$Tasks = New-Object System.Collections.Generic.List[object]
function Add-Task([string]$Id, [string]$Text, [bool]$Done, [bool]$Default = $true) {
    $Tasks.Add([pscustomobject]@{ Id = $Id; Text = $Text; Done = $Done; Default = $Default })
}

if (-not $CodeCmd -and $HasWinget)   { Add-Task 'vscodeinst' 'VS Code を入れる（winget）' $false }
if (-not $PythonExe -and $HasWinget) { Add-Task 'python' 'Python 3 を入れる（winget。PlatformIO のインストールに必要）' (Test-Core) }
if ($BadPath) {
    Add-Task 'corepath' "PlatformIO の場所を $SafeCoreDir にする（ユーザー名に日本語・空白があるため）" (Test-CorePath)
}
Show-Check 'VS Code の拡張を調べています' 40
if ($CodeCmd -or $HasWinget) { Add-Task 'ext' 'VS Code に PlatformIO IDE 拡張を入れる' (Test-Ext) }
Show-Check 'PlatformIO を調べています' 60
Add-Task 'core'     'PlatformIO Core を入れる'                                       (Test-Core)
Add-Task 'pkgs'     'ESP32 のツールとライブラリを先にダウンロード（数分〜十数分）'   (Test-Pkgs)
Add-Task 'register' 'meridian-helper:// を登録（HTML を直接開いても動くように）'     (Test-Register)
Show-Check 'ファイアウォールと既定のブラウザを調べています' 80
Add-Task 'firewall' "ファイアウォールで UDP $UdpPort を許可（コンソール用）【管理者】" (Test-Firewall)
Add-Task 'browser'  '既定のブラウザを Chrome か Edge にする（設定画面を開きます）'    (Test-Browser)
if ($CodeCmd -or $HasWinget) { Add-Task 'vscode' '最後に VS Code でプロジェクトを開く' $false }
Write-Progress -Id 2 -Activity 'いまの状態を調べています' -Completed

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
        $prefix = if ($t.Done) { '［済］' } else { '［未］' }
        $i = $list.Items.Add("$prefix $($t.Text)")
        if (-not $t.Done -and $t.Default) { $list.SetItemChecked($i, $true) }
    }

    $label = New-Object System.Windows.Forms.Label
    $label.Text = "実行する作業にチェックを入れてください。「［済］」は終わっている作業です。`n【管理者】の作業は、Windows の確認画面（UAC）が出ます。"
    $label.Dock = 'Top'
    $label.Height = 56
    $label.Padding = New-Object System.Windows.Forms.Padding(8)

    $panel = New-Object System.Windows.Forms.FlowLayoutPanel
    $panel.Dock = 'Bottom'
    $panel.Height = 48
    $panel.FlowDirection = 'RightToLeft'
    $cancel = New-Object System.Windows.Forms.Button
    $cancel.Text = 'やめる'; $cancel.DialogResult = 'Cancel'; $cancel.AutoSize = $true
    $ok = New-Object System.Windows.Forms.Button
    $ok.Text = '実行'; $ok.DialogResult = 'OK'; $ok.AutoSize = $true
    $panel.Controls.Add($cancel); $panel.Controls.Add($ok)
    $form.AcceptButton = $ok; $form.CancelButton = $cancel

    $form.Controls.Add($list); $form.Controls.Add($panel); $form.Controls.Add($label)
    if ($form.ShowDialog() -ne 'OK') { return $null }
    $chosen = @()
    for ($i = 0; $i -lt $Tasks.Count; $i++) { if ($list.GetItemChecked($i)) { $chosen += $Tasks[$i].Id } }
    return ,$chosen
}

$Choice = Show-Checklist
if ($null -eq $Choice) { Write-Log 'キャンセルされました'; exit 0 }
function Want([string]$Id) { $Choice -contains $Id }
Write-Log "選択: $($Choice -join ' ')"

$Tmp = Join-Path ([IO.Path]::GetTempPath()) ("meridian_setup_" + [guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $Tmp | Out-Null

try {
    # ---- 3. winget で足りないアプリを入れる ----
    $wingetOpts = @('--exact', '--scope', 'user', '--accept-package-agreements', '--accept-source-agreements')
    if (Want 'vscodeinst') {
        if (Ask "winget で VS Code（Microsoft.VisualStudioCode）を入れます。よろしいですか？") {
            $rc = Invoke-Step 'VS Code' 'winget.exe' (@('install', '--id', 'Microsoft.VisualStudioCode') + $wingetOpts)
            $CodeCmd = Find-Code
            if ($CodeCmd) { Add-Result '✔ VS Code' } else { Add-Result "✗ VS Code: 失敗（終了コード $rc）" }
        } else { Add-Result '－ VS Code: 実行しませんでした' }
    }
    if (Want 'python') {
        if (Ask "winget で Python 3.12（Python.Python.3.12）を入れます。よろしいですか？") {
            $rc = Invoke-Step 'Python' 'winget.exe' (@('install', '--id', 'Python.Python.3.12') + $wingetOpts)
            $PythonExe = Find-Python
            if ($PythonExe) { Add-Result "✔ Python: $PythonExe" } else { Add-Result "✗ Python: 失敗（終了コード $rc）" }
        } else { Add-Result '－ Python: 実行しませんでした' }
    }

    # ---- 4. PlatformIO の場所（ユーザー名に日本語・空白があるとき） ----
    if (Want 'corepath') {
        $msg = "ユーザーフォルダ（$env:USERPROFILE）に日本語か空白が含まれています。`n" +
               "このままだと ESP32 のビルドに失敗することがあるので、PlatformIO の場所を $SafeCoreDir にします。`n`n" +
               "・ユーザー環境変数 PLATFORMIO_CORE_DIR = $SafeCoreDir`n" +
               "・.env（エディタ用、このフォルダ）にも同じ値を書く`n`n" +
               "すでに $env:USERPROFILE\.platformio に入っている PlatformIO は使われなくなり、入れ直しになります。`n" +
               "設定後は VS Code を一度閉じて開き直してください。"
        if (Ask $msg) {
            [Environment]::SetEnvironmentVariable('PLATFORMIO_CORE_DIR', $SafeCoreDir, 'User')
            $env:PLATFORMIO_CORE_DIR = $SafeCoreDir
            if (-not (Test-Path $EnvFile)) {
                $text = "# PC-specific paths for Meridian_LITE. Not shared (see .env.example)`nPLATFORMIO_CORE_DIR=$SafeCoreDir`n"
                [IO.File]::WriteAllText($EnvFile, $text, (New-Object System.Text.UTF8Encoding $false))
            }
            Add-Result "✔ PlatformIO の場所: $SafeCoreDir"
        } else { Add-Result '－ PlatformIO の場所: 変えませんでした' }
    }

    # ---- 5. PlatformIO ----
    if (Want 'ext') {
        if (-not $CodeCmd) { Add-Result '✗ PlatformIO IDE 拡張: VS Code がないので飛ばしました' }
        else {
            $rc = Invoke-Step 'PlatformIO IDE 拡張' $CodeCmd @('--install-extension', 'platformio.platformio-ide')
            if ($rc -eq 0) { Add-Result '✔ PlatformIO IDE 拡張' } else { Add-Result '✗ PlatformIO IDE 拡張: 失敗' }
        }
    }

    if (Want 'core') {
        if (-not $PythonExe) { Add-Result '✗ PlatformIO Core: Python がないので飛ばしました' }
        elseif (Ask "PlatformIO の公式インストーラをダウンロードして実行します。`n`n$InstallerUrl`n`n入れる場所: $(Get-PioHome)`n（VS Code の拡張が初回に自動でやることと同じです）") {
            $installer = Join-Path $Tmp 'get-platformio.py'
            try {
                [Net.ServicePointManager]::SecurityProtocol = [Net.SecurityProtocolType]::Tls12
                Invoke-WebRequest -Uri $InstallerUrl -OutFile $installer -UseBasicParsing
                $rc = Invoke-Step 'PlatformIO Core' $PythonExe @($installer)
                if ($rc -eq 0 -and (Test-Core)) { Add-Result '✔ PlatformIO Core' } else { Add-Result '✗ PlatformIO Core: 失敗（ログを確認）' }
            } catch { Add-Result "✗ PlatformIO Core: ダウンロードできませんでした（$($_.Exception.Message)）" }
        } else { Add-Result '－ PlatformIO Core: 実行しませんでした' }
    }

    if (Want 'pkgs') {
        if (-not (Test-Core)) { Add-Result '✗ ESP32 ツールのダウンロード: PlatformIO Core がないので飛ばしました' }
        elseif (Ask "platformio.ini に書かれた ESP32 用のツールとライブラリをダウンロードします。`n（数百 MB、数分〜十数分かかります。ビルドや書き込みはしません）`n`n処理中はこの黒い画面に進捗バーと経過時間が出ます。詳しい実行ログは終了後に表示されます。") {
            $rc = Invoke-Step 'ESP32 ツールとライブラリ' (Get-PioExe) @('pkg', 'install', '-d', $Project)
            if ($rc -eq 0) { Add-Result '✔ ESP32 ツールとライブラリ' } else { Add-Result '✗ ESP32 ツールのダウンロード: 失敗（ログを確認）' }
        } else { Add-Result '－ ESP32 ツールのダウンロード: 実行しませんでした' }
    }

    if (Want 'register') {
        if (-not (Test-Core)) { Add-Result '✗ meridian-helper:// の登録: PlatformIO Core がないので飛ばしました（Build が動かなくなるため）' }
        else {
            $rc = Invoke-Step 'meridian-helper:// の登録' (Get-PioPy) @($Helper, '--register')
            if ($rc -eq 0) { Add-Result '✔ meridian-helper:// を登録（フォルダを移動したら登録し直してください）' }
            else { Add-Result '✗ meridian-helper:// の登録: 失敗' }
        }
    }

    # ---- 6. 管理者の作業（ファイアウォール） ----
    if (Want 'firewall') {
        # Block rules for the Python of PlatformIO are removed in the same admin step, only if the user agrees
        $blocks = @(Get-BlockRules)
        $removeBlocks = $false
        if ($blocks.Count -gt 0) {
            $blocks | ForEach-Object { Write-Log "ブロックの規則: $($_.DisplayName) ($($_.Name))" }
            $list = ($blocks | ForEach-Object { "・$($_.DisplayName)" } | Sort-Object -Unique) -join "`n"
            $removeBlocks = Ask ("PlatformIO の Python の受信を「ブロック」する規則があります（Windows の「アクセスを許可しますか？」で「キャンセル」を押すと作られます）。`n" +
                "ブロックの規則は許可の規則より優先されるので、このままではコンソールがボードからのデータを受け取れません。`n`n" +
                "$list`n対象: $((Get-PioPythons) -join ', ')`n`nこのあとの管理者の作業で、この規則も削除しますか？")
        }
        $askText = "Windows のファイアウォールに、次の受信の規則を追加します（もうあるときは追加しません）。`n`n・名前: $RuleName`n・UDP $UdpPort（ボードからコンソールへのデータ）`n・同じネットワーク（LocalSubnet）からだけ`n"
        if ($removeBlocks) { $askText += "`nPython をブロックする規則（$($blocks.Count) 個）も削除します。`n" }
        if (Ask "$askText`nこのあと Windows の確認画面（UAC）が出るので「はい」を押してください。") {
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
                if ($p.ExitCode -eq 0 -and (Test-Firewall)) { Add-Result "✔ ファイアウォール: UDP $UdpPort を許可" }
                elseif ($p.ExitCode -eq 0 -and @(Get-BlockRules).Count -gt 0) {
                    Add-Result ("✗ ファイアウォール: UDP $UdpPort の許可はありますが、PlatformIO の Python をブロックする規則が残っています。" +
                        "コンソールはデータを受け取れません（このセットアップをもう一度実行して削除するか、" +
                        "「セキュリティが強化された Windows Defender ファイアウォール」→ 受信の規則 で、python の「ブロック」の規則を削除してください）")
                }
                else { Add-Result '✗ ファイアウォール: 失敗（ログを確認）' }
            } catch { Add-Result '✗ ファイアウォール: キャンセルされました' }
        } else { Add-Result '－ ファイアウォール: 実行しませんでした' }
    }

    # ---- 7. 既定のブラウザ（Windows では設定画面からしか変えられない） ----
    if (Want 'browser') {
        Start-Process 'ms-settings:defaultapps'
        Info "「既定のアプリ」の設定画面を開きました。`n`nGoogle Chrome（または Microsoft Edge）を選び、「既定値に設定」を押してください。`n（PlatformIO の Open Config Editor などは既定のブラウザで開きます。Firefox では保存と USB 書き込みが動きません）"
        Add-Result '… 既定のブラウザ: 設定画面を開きました'
    }
}
finally {
    Remove-Item -Recurse -Force $Tmp -ErrorAction SilentlyContinue
}

# ---- 8. まとめ ----
$ports = [System.IO.Ports.SerialPort]::GetPortNames()
$notes = if ($ports.Count -gt 0) { "・いま使える COM ポート: $($ports -join ', ')" } else { "・COM ポートが見つかりません（ESP32 をつないでいなければ問題ありません）" }
if (Want 'corepath') { $notes += "`n・VS Code を開いていたら、一度閉じて開き直してください（PlatformIO の場所の変更を反映するため）。" }
if ($Results.Count -eq 0) { $Results.Add('（実行した作業はありません）') }
Info (($Results -join "`n") + "`n`n$notes`n`nログ: $Log")

if (Want 'vscode') {
    $CodeCmd = Find-Code
    if ($CodeCmd) {
        Start-Process -FilePath $CodeCmd -ArgumentList "`"$Project`""
        Info "VS Code で Meridian_LITE_for_ESP32 を開きました。続けて画面で次を行ってください。`n`n1. 「このフォルダ内のファイルの作成者を信頼しますか？」と出たら「はい、作成者を信頼します」`n2. 左端のアリのアイコン → Project Tasks の読み込みが終わるのを待つ`n3. esp32dev → Custom → Open Config Editor（または Open Console）"
    }
}

Write-Log '===== セットアップ終了 ====='
