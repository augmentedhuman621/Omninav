# =============================================================================
#  OmniNav STM32 -- one-shot "build + flash + read the serial port"
#
#  This script proves that the Keil project can be built and flashed without a
#  human clicking F7 / F8 in uVision: the lead (an AI) can run it unattended.
#
#  Usage (from <repo>\stm32_fw\tools with pwsh):
#     .\build_flash.ps1                 # full rebuild + download + 4 s of serial
#     .\build_flash.ps1 -BuildOnly      # build only
#     .\build_flash.ps1 -FlashOnly      # download only (requires a previous build)
#     .\build_flash.ps1 -NoSerial       # build + download, skip the serial read
#
#  Requires Keil MDK in D:\Keil_v5 (UV4.exe at D:\Keil_v5\UV4\UV4.exe).
#  UV4 exit codes: 0=no errors or warnings 1=warnings 2=errors 3=fatal
#                  11=cannot open the project 20=command-line error
# =============================================================================

[CmdletBinding()]
param(
    [switch]$BuildOnly,
    [switch]$FlashOnly,
    [switch]$NoSerial,
    [string]$ComPort = 'COM9',
    [int]$SerialSeconds = 4
)

$ErrorActionPreference = 'Continue'

$Uv4   = 'D:\Keil_v5\UV4\UV4.exe'
$Root  = Split-Path -Parent $PSScriptRoot          # ...\stm32_fw
$Proj  = Join-Path $Root 'MDK-ARM\OmniNav_STM32.uvprojx'
$ObjD  = Join-Path $Root 'MDK-ARM\Objects'
$AxF   = Join-Path $ObjD 'OmniNav_STM32.axf'
$Tmp   = Join-Path $Root '_probe'
$BLog  = Join-Path $Tmp 'build.log'
$FLog  = Join-Path $Tmp 'flash.log'

if (-not (Test-Path $Uv4))  { Write-Host "[X] not found: $Uv4" -ForegroundColor Red; exit 11 }
if (-not (Test-Path $Proj)) { Write-Host "[X] not found: $Proj" -ForegroundColor Red; exit 11 }
if (-not (Test-Path $Tmp))  { New-Item -ItemType Directory -Force -Path $Tmp | Out-Null }

# ---------------------------------------------------------------- build
if (-not $FlashOnly) {
    Write-Host '== 1. uVision full rebuild (UV4 -r) ==' -ForegroundColor Cyan
    Remove-Item $BLog -Force -ErrorAction SilentlyContinue
    $sw = [System.Diagnostics.Stopwatch]::StartNew()
    $p  = Start-Process -FilePath $Uv4 -ArgumentList @('-j0', '-r', $Proj, '-o', $BLog) -Wait -PassThru
    $sw.Stop()
    $code = $p.ExitCode
    Write-Host ("   UV4 -r EXIT={0}   elapsed {1:N1} s" -f $code, $sw.Elapsed.TotalSeconds)

    # Print the verdict lines only -- all 743 warnings live in the ST HAL headers
    # and would drown the useful information.
    if (Test-Path $BLog) {
        Get-Content $BLog | Select-String -Pattern 'Program Size|Error\(s\)|Build Time Elapsed' |
            ForEach-Object { "   $_" }
    }
    if ($code -ge 2) { Write-Host '[X] build failed, see _probe\build.log' -ForegroundColor Red; exit $code }
    if (-not (Test-Path $AxF)) { Write-Host "[X] no output: $AxF" -ForegroundColor Red; exit 2 }
    Write-Host ("   [OK] axf = {0} B" -f (Get-Item $AxF).Length) -ForegroundColor Green
}

if ($BuildOnly) { exit 0 }

# ---------------------------------------------------------------- flash
Write-Host '== 2. Download to Flash (UV4 -f, ST-Link SWD) ==' -ForegroundColor Cyan
Remove-Item $FLog -Force -ErrorAction SilentlyContinue
$sw2 = [System.Diagnostics.Stopwatch]::StartNew()
$p2  = Start-Process -FilePath $Uv4 -ArgumentList @('-j0', '-f', $Proj, '-o', $FLog) -Wait -PassThru
$sw2.Stop()
Write-Host ("   UV4 -f EXIT={0}   elapsed {1:N1} s" -f $p2.ExitCode, $sw2.Elapsed.TotalSeconds)
if (Test-Path $FLog) { Get-Content $FLog | ForEach-Object { "   $_" } }
if ($p2.ExitCode -ne 0) {
    Write-Host '[!] download failed. Common causes:' -ForegroundColor Yellow
    Write-Host '      - Cannot access target  -> board not powered on its own (3.3 V pin of the ST-Link cannot carry it)'
    Write-Host '      - No Cortex-M SW Device -> SWD wiring (1=3.3 V, 7=SWDIO, 9=SWCLK, any GND)'
    Write-Host '      - clone ST-Link         -> Debug->Settings, set Reset to "Connect under Reset"'
    exit $p2.ExitCode
}

# ---------------------------------------------------------------- serial readback
if (-not $NoSerial) {
    Write-Host ("== 3. read {0} s from {1} ==" -f $SerialSeconds, $ComPort) -ForegroundColor Cyan
    try {
        $sp = New-Object System.IO.Ports.SerialPort $ComPort, 115200, 'None', 8, 'One'
        # Set these to false BEFORE Open: the CH340 DTR/RTS lines drive the one-key
        # download circuit (BOOT0/NRST) and would drag the STM32 into the bootloader.
        $sp.DtrEnable  = $false
        $sp.RtsEnable  = $false
        $sp.ReadTimeout = 500
        $sp.Open()
        Start-Sleep -Milliseconds 300
        $sb = [System.Text.StringBuilder]::new()
        $sw3 = [System.Diagnostics.Stopwatch]::StartNew()
        while ($sw3.Elapsed.TotalSeconds -lt $SerialSeconds) {
            try { $null = $sb.Append($sp.ReadExisting()) } catch { }
            Start-Sleep -Milliseconds 80
        }
        $sp.Close()
        $text = $sb.ToString()
        Write-Host ("   read {0} characters" -f $text.Length)
        $text -split "`r`n" | ForEach-Object { "   | $_" }
        if ($text.Length -gt 0) { Write-Host '   [OK] serial output present, firmware is running' -ForegroundColor Green }
        else { Write-Host '   [!] no bytes. Is the board running? Right port? (use -ComPort COMx)' -ForegroundColor Yellow }
    }
    catch { Write-Host ("   [X] cannot open {0}: {1}" -f $ComPort, $_.Exception.Message) -ForegroundColor Red; exit 3 }
}

exit 0
