# =============================================================================
#  dismiss_stlink_popup.ps1
#  Purpose: unattended dismissal of the modal dialog Keil shows every time it
#           connects to the ST-Link:
#           "ST-LINK Firmware Upgrade / Old ST-LINK firmware detected."
#
#  Behaviour: only click No (= refuse the upgrade), never Yes.
#           NEVER change this to click Yes -- a failed upgrade bricks clone ST-Links.
#
#  Usage: powershell.exe -NoProfile -ExecutionPolicy Bypass -File dismiss_stlink_popup.ps1 -Seconds 180
#
#  Background: that dialog blocks UV4 -f (flashing) until somebody clicks No
#              (measured: 85 s stuck). UV4 -r (build) does not touch the probe,
#              so it is unaffected.
#
#  2026-10-07 fix (real bug found by the core-link-dev run):
#     The old version enumerated windows with
#         Get-Process | Where-Object { $_.MainWindowHandle -ne 0 }
#     but the dialog belongs to the HEADLESS UV4.exe itself and a headless UV4 has
#     MainWindowHandle = 0, so the dialog was never enumerated and the script was
#     useless (4 of 5 flashes hung on the dialog).
#     It now uses EnumWindows over ALL top-level windows, independent of processes.
#     Note: the same UV4 process also owns a second hidden #32770 window
#     ("Find Trace", no No button), hence the double filter: title contains
#     ST-LINK AND a real No button exists.
# =============================================================================
param(
    [int]$Seconds = 180,          # how long to watch
    [int]$PollMs   = 250,         # poll interval
    [switch]$Quiet
)

Add-Type @'
using System;
using System.Text;
using System.Runtime.InteropServices;
public class W32Popup {
    public delegate bool EnumProc(IntPtr hWnd, IntPtr lParam);
    [DllImport("user32.dll", CharSet=CharSet.Unicode, SetLastError=true)]
    public static extern bool EnumWindows(EnumProc lpEnumFunc, IntPtr lParam);
    [DllImport("user32.dll", CharSet=CharSet.Unicode, SetLastError=true)]
    public static extern bool EnumChildWindows(IntPtr hWndParent, EnumProc lpEnumFunc, IntPtr lParam);
    [DllImport("user32.dll", CharSet=CharSet.Unicode, SetLastError=true)]
    public static extern int GetWindowText(IntPtr hWnd, StringBuilder lpString, int nMaxCount);
    [DllImport("user32.dll", CharSet=CharSet.Unicode, SetLastError=true)]
    public static extern int GetClassName(IntPtr hWnd, StringBuilder lpClassName, int nMaxCount);
    [DllImport("user32.dll", CharSet=CharSet.Unicode, SetLastError=true)]
    public static extern bool IsWindowVisible(IntPtr hWnd);
    [DllImport("user32.dll", CharSet=CharSet.Unicode, SetLastError=true)]
    public static extern IntPtr SendMessage(IntPtr hWnd, uint Msg, IntPtr wParam, IntPtr lParam);

    public static string Text(IntPtr h) {
        StringBuilder sb = new StringBuilder(512);
        GetWindowText(h, sb, sb.Capacity);
        return sb.ToString();
    }
    public static string Cls(IntPtr h) {
        StringBuilder sb = new StringBuilder(256);
        GetClassName(h, sb, sb.Capacity);
        return sb.ToString();
    }
}
'@

$BM_CLICK = 0x00F5

# --- core logic: click No only ----------------------------------------
function Invoke-DismissOnce {
    param([switch]$Verbose2)
    $script:killed = 0
    $tops = New-Object System.Collections.ArrayList

    # Key fix: EnumWindows lists ALL top-level windows, no process lookup involved.
    $cbTop = [W32Popup+EnumProc]{
        param($h, $lp)
        if ([W32Popup]::Cls($h) -eq '#32770') { $null = $script:tops.Add($h) }
        return $true
    }
    $script:tops = $tops
    $null = [W32Popup]::EnumWindows($cbTop, [IntPtr]::Zero)

    foreach ($h in $script:tops) {
        $title = [W32Popup]::Text($h)
        if ($title -notmatch 'ST-?LINK') { continue }

        # Look for a child button whose text is No / &No.
        $script:btnNo = [IntPtr]::Zero
        $cbChild = [W32Popup+EnumProc]{
            param($child, $lp)
            $t = [W32Popup]::Text($child)
            if ($t -eq 'No' -or $t -eq '&No') { $script:btnNo = $child }
            return $true
        }
        $null = [W32Popup]::EnumChildWindows($h, $cbChild, [IntPtr]::Zero)

        if ($script:btnNo -ne [IntPtr]::Zero) {
            $null = [W32Popup]::SendMessage($script:btnNo, $BM_CLICK, [IntPtr]::Zero, [IntPtr]::Zero)
            $script:killed++
            if (-not $Quiet) { "   [dismiss] clicked No: `"$title`"  hwnd=$h  (#$script:killed)" }
        }
    }
    return $script:killed
}

if (-not $Quiet) { "   [dismiss] watching for $Seconds s (click No whenever the dialog appears)" }

$total = 0
$deadline = (Get-Date).AddSeconds($Seconds)
while ((Get-Date) -lt $deadline) {
    $total += (Invoke-DismissOnce)
    Start-Sleep -Milliseconds $PollMs
}

if (-not $Quiet) { "   [dismiss] watch finished, dismissed $total dialog(s)" }
exit 0
