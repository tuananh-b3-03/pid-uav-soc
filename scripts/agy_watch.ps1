# agy_watch.ps1 - live view of what the Antigravity worker / ask_gemini bridge is doing.
# Opened automatically (window title "agy live") by ask_gemini.ps1 / agy_worker.ps1, or by hand:
#   powershell -NoProfile -ExecutionPolicy Bypass -File scripts\agy_watch.ps1
# Follows .ai_workspace/agy_live.current (path of the newest run log) and pretty-prints its stream-json events.
# Read-only: it never writes anything. Close the window when done.
param([int]$PollMs = 300)
$Host.UI.RawUI.WindowTitle = "agy live"
try { [Console]::OutputEncoding = New-Object Text.UTF8Encoding $false } catch {}
$root = (Resolve-Path "$PSScriptRoot\..").Path
$ptr = Join-Path $root ".ai_workspace\agy_live.current"

function Short([string]$s, [int]$n = 150) { if (-not $s) { return "" }; $s = $s -replace "\s+", " "; if ($s.Length -gt $n) { $s.Substring(0, $n) + "..." } else { $s } }
function Rel([string]$p) { if ($p -and $p.StartsWith($root, [StringComparison]::OrdinalIgnoreCase)) { $p.Substring($root.Length + 1) } else { $p } }
$inText = $false
function EndText { if ($script:inText) { Write-Host ""; $script:inText = $false } }

function Show([string]$line) {
    if (-not $line.Trim()) { return }
    try { $e = $line | ConvertFrom-Json } catch { EndText; Write-Host (Short $line) -ForegroundColor DarkGray; return }
    $now = Get-Date -Format "HH:mm:ss"
    switch ($e.event) {
        "note" {
            EndText
            $c = switch ($e.level) { "error" { "Red" } "warn" { "Yellow" } "ok" { "Green" } default { "Cyan" } }
            Write-Host "[$($e.time)] $($e.text)" -ForegroundColor $c
        }
        "init" { EndText; Write-Host "[$now] agy start  model=$($e.init.model)  cwd=$(Rel $e.init.cwd)" -ForegroundColor Cyan }
        "step_update" {
            $u = $e.step_update
            if ($u.step_type -eq "agent_response") {
                if ($u.text_delta) {
                    if (-not $script:inText) { Write-Host "[$now] " -NoNewline -ForegroundColor DarkGray; $script:inText = $true }
                    Write-Host $u.text_delta -NoNewline -ForegroundColor Gray
                }
                if ($u.state -eq "DONE" -and $u.usage) {
                    EndText
                    Write-Host ("          (think {0:N1}s, out {1} tok)" -f $u.duration_seconds, $u.usage.output_tokens) -ForegroundColor DarkGray
                }
            } elseif ($u.step_type -eq "tool") {
                $p = $u.tool_info.parameters
                $arg = ""
                if ($p) {
                    foreach ($k in @("CommandLine", "AbsolutePath", "Path", "TargetFile", "File", "Query", "SearchPath", "Url")) {
                        if ($p.$k) { $arg = Rel ([string]$p.$k); break }
                    }
                    if (-not $arg) { $arg = Short (($p | ConvertTo-Json -Compress)) 120 }
                }
                if ($u.state -eq "ACTIVE") {
                    EndText
                    $c = if ($u.tool_name -match "command") { "Yellow" } elseif ($u.tool_name -match "write|edit|replace") { "Magenta" } else { "White" }
                    Write-Host "[$now] > $($u.tool_name)  $arg" -ForegroundColor $c
                } elseif ($u.state -eq "DONE") {
                    if ($u.duration_seconds -ge 5) { Write-Host ("          done {0:N0}s" -f $u.duration_seconds) -ForegroundColor DarkGray }
                } else {
                    EndText; Write-Host "[$now]   $($u.tool_name) $($u.state)" -ForegroundColor Red
                }
            }
        }
        "result" {
            EndText
            $r = $e.result
            $c = if ($r.status -eq "SUCCESS") { "Green" } else { "Red" }
            Write-Host ("[$now] RESULT {0}  {1:N0}s  tokens in={2} out={3}" -f $r.status, $r.duration_seconds, $r.usage.input_tokens, $r.usage.output_tokens) -ForegroundColor $c
            if ($r.denied_actions) { Write-Host "          denied: $(($r.denied_actions | ForEach-Object { $_.action }) -join ', ')" -ForegroundColor Yellow }
            if ($r.error) { Write-Host "          error: $(Short $r.error 300)" -ForegroundColor Red }
        }
    }
}

Write-Host "agy live - waiting for runs (pointer: .ai_workspace\agy_live.current). Ctrl+C or close to stop." -ForegroundColor DarkCyan
$cur = ""; $pos = 0L; $buf = ""; $seen = @{}
while ($true) {
    $target = ""
    if (Test-Path $ptr) { try { $target = ([IO.File]::ReadAllText($ptr)).Trim() } catch {} }
    if ($target -and $target -ne $cur) {
        # remember how far each file was shown, so switching back (agy events -> notes log) never replays
        EndText
        if ($cur) { $seen[$cur] = $pos }
        $cur = $target; $buf = ""
        $pos = if ($seen.ContainsKey($cur)) { $seen[$cur] } else { 0L }
        if (-not $cur.EndsWith(".agy") -and $pos -eq 0) { Write-Host ""; Write-Host "===== $(Rel $cur) =====" -ForegroundColor DarkCyan }
    }
    if ($cur -and (Test-Path $cur)) {
        try {
            $fs = New-Object IO.FileStream($cur, [IO.FileMode]::Open, [IO.FileAccess]::Read, [IO.FileShare]::ReadWrite -bor [IO.FileShare]::Delete)
            if ($fs.Length -gt $pos) {
                $fs.Seek($pos, [IO.SeekOrigin]::Begin) | Out-Null
                $bytes = New-Object byte[] ($fs.Length - $pos)
                $n = $fs.Read($bytes, 0, $bytes.Length); $pos += $n
                $buf += [Text.Encoding]::UTF8.GetString($bytes, 0, $n)
                $parts = $buf -split "`n"
                $buf = $parts[-1]
                if ($parts.Count -gt 1) { foreach ($l in $parts[0..($parts.Count - 2)]) { Show $l } }
            }
            $fs.Close()
        } catch {}
    }
    Start-Sleep -Milliseconds $PollMs
}
