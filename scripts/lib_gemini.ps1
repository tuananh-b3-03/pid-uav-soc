# Shared helpers: Antigravity CLI (agy) first, Gemini API key pool as fallback.
# Dot-source:  . "$PSScriptRoot\lib_gemini.ps1"
# ASCII only (PowerShell 5.1 reads BOM-less files as ANSI).

function Get-AgyPath {
    $c = Get-Command agy -ErrorAction SilentlyContinue
    if ($c) { return $c.Source }
    $pkgs = Join-Path $env:LOCALAPPDATA "Microsoft\WinGet\Packages"
    $hit = Get-ChildItem $pkgs -Filter "Google.AntigravityCLI_*" -Directory -ErrorAction SilentlyContinue |
        ForEach-Object { Join-Path $_.FullName "agy.exe" } | Where-Object { Test-Path $_ } | Select-Object -First 1
    if ($hit) { return $hit }
    $p2 = Join-Path $env:LOCALAPPDATA "agy\bin\agy.exe"
    if (Test-Path $p2) { return $p2 }
    return $null
}

function Get-GeminiKeys {
    $raw = [Environment]::GetEnvironmentVariable("GEMINI_API_KEYS", "User")
    if (-not $raw) { $raw = $env:GEMINI_API_KEYS }
    if (-not $raw) { $raw = [Environment]::GetEnvironmentVariable("GEMINI_API_KEY", "User") }
    if (-not $raw) { return @() }
    return @($raw -split "," | ForEach-Object { $_.Trim() } | Where-Object { $_ })
}

# ---------- live log (watched by scripts/agy_watch.ps1 in its own window) ----------
# Each run gets .ai_workspace/agy_runs/<stamp>_<tag>.jsonl; .ai_workspace/agy_live.current points at the newest one.
function New-AgyRunLog {
    param([string]$Root, [string]$Tag = "run")
    $dir = Join-Path $Root ".ai_workspace/agy_runs"
    New-Item -ItemType Directory -Force -Path $dir | Out-Null
    $f = Join-Path $dir ("{0}_{1}.jsonl" -f (Get-Date -Format "yyyyMMdd_HHmmss"), ($Tag -replace '[^A-Za-z0-9_-]', '_'))
    [IO.File]::WriteAllText($f, "", (New-Object Text.UTF8Encoding $false))
    [IO.File]::WriteAllText((Join-Path $Root ".ai_workspace/agy_live.current"), $f, (New-Object Text.UTF8Encoding $false))
    return $f
}
function Write-AgyNote {
    param([string]$Log, [string]$Text, [string]$Level = "info")
    if (-not $Log) { return }
    $line = (@{ event = "note"; level = $Level; time = (Get-Date -Format "HH:mm:ss"); text = $Text } | ConvertTo-Json -Compress)
    [IO.File]::AppendAllText($Log, "$line`n", (New-Object Text.UTF8Encoding $false))
}
# Opens the watcher window once (matched by command line: under Windows Terminal the window title is not visible).
function Start-AgyWatch {
    param([string]$Root)
    $open = Get-CimInstance Win32_Process -Filter "Name='powershell.exe'" -ErrorAction SilentlyContinue |
        Where-Object { $_.CommandLine -match 'agy_watch\.ps1' }
    if ($open) { return }
    Start-Process powershell.exe -ArgumentList @("-NoProfile", "-ExecutionPolicy", "Bypass", "-NoExit", "-File",
        "`"$(Join-Path $Root 'scripts/agy_watch.ps1')`"") -WorkingDirectory $Root | Out-Null
}

# Runs one headless agy turn (stream-json -> LogFile, so the watcher window shows it live).
# The prompt lives in a file (no quoting / encoding issues on the command line).
# Returns @{ ok; text; error; model; usage; denied; seconds; tools }
function Invoke-AgyAsk {
    param(
        [Parameter(Mandatory = $true)][string]$PromptFile,
        [Parameter(Mandatory = $true)][string]$LogFile,
        [string]$Model = "gemini-3.8-flash-high",
        [int]$TimeoutMin = 10,
        [string]$SettingsFile,
        [string]$Mode = "",
        [string[]]$AddDirs = @(),
        [string]$WorkDir = (Get-Location).Path,
        [string]$Task = "Read the file {0} and do exactly what it asks. Reply with the answer only.",
        [string]$Conversation = "",      # resume this agy conversation (--conversation <id>)
        [string]$SideTag = "agy"         # side file suffix for the agy events of this call
    )
    $r = @{ ok = $false; text = ""; error = ""; model = $Model; usage = $null; denied = @(); seconds = 0; tools = 0; conversation = "" }
    $agy = Get-AgyPath
    if (-not $agy) { $r.error = "agy not installed"; return $r }

    $errF = "$LogFile.stderr.txt"
    $pf = (Resolve-Path $PromptFile).Path
    $argList = @("-p", ('"' + ($Task -f $pf) + '"'),
                 "--model", $Model, "--output-format", "stream-json", "--disable-slash-commands",
                 "--print-timeout", "$($TimeoutMin)m")
    if ($Mode) { $argList += @("--mode", $Mode) }
    if ($Conversation) { $argList += @("--conversation", $Conversation) }
    if ($SettingsFile) { $argList += @("--settings", "`"$((Resolve-Path $SettingsFile).Path)`"") }
    foreach ($d in $AddDirs) { $argList += @("--add-dir", "`"$d`"") }

    $t0 = Get-Date
    # Start-Process overwrites its redirect target, so agy events go to a side file next to the notes log
    $live = "$LogFile.$SideTag"
    $ptrFile = Join-Path (Split-Path (Split-Path $LogFile -Parent) -Parent) "agy_live.current"
    [IO.File]::WriteAllText($ptrFile, $live, (New-Object Text.UTF8Encoding $false))
    $proc = Start-Process -FilePath $agy -ArgumentList $argList -WorkingDirectory $WorkDir -NoNewWindow -PassThru `
        -RedirectStandardOutput $live -RedirectStandardError $errF
    $timedOut = -not $proc.WaitForExit(($TimeoutMin + 1) * 60 * 1000)
    if ($timedOut) { try { $proc.Kill() } catch {} }
    $r.seconds = [int]((Get-Date) - $t0).TotalSeconds
    $lines = @(); $err = ""
    if (Test-Path $live) { $lines = @([IO.File]::ReadAllLines($live)) }
    if (Test-Path $errF) { $err = (Get-Content $errF -Raw -Encoding UTF8); if ($err) { $err = $err.Trim() } }
    # agy events stay in <run>.jsonl.agy (kept for metrics); point the watcher back at the notes log
    [IO.File]::WriteAllText($ptrFile, $LogFile, (New-Object Text.UTF8Encoding $false))
    if ($timedOut) { $r.error = "agy hard timeout after $($TimeoutMin + 1) min"; return $r }

    $r.tools = @($lines | Where-Object { $_ -match '"step_type":"tool"' -and $_ -match '"state":"DONE"' }).Count
    $resLine = $lines | Where-Object { $_ -match '^\{"event":"result"' } | Select-Object -Last 1
    if (-not $resLine) { $r.error = "agy exit $($proc.ExitCode), no result event; stderr: $err"; return $r }
    try { $j = ($resLine | ConvertFrom-Json).result } catch { $r.error = "agy result is not JSON"; return $r }
    $r.usage = $j.usage
    $r.conversation = $j.conversation_id
    if ($j.denied_actions) { $r.denied = @($j.denied_actions | ForEach-Object { $_.action }) }
    if ($j.status -ne "SUCCESS" -or -not $j.response -or -not $j.response.Trim()) {
        $msg = if ($j.error) { $j.error } else { "status=$($j.status), empty response; stderr: $err" }
        $r.error = "agy: $msg"
        return $r
    }
    $r.ok = $true; $r.text = $j.response
    return $r
}

# Gemini REST API with key rotation. Key goes in the header, never in the URL.
# 429/5xx/timeout -> next key; 404 -> next model; 400/403 -> next key (invalid key) .
# Returns @{ ok; text; error; model; key; usage }
function Invoke-GeminiApi {
    param(
        [Parameter(Mandatory = $true)][string]$Prompt,
        [string[]]$Models = @("gemini-3.5-flash-lite"),
        [int]$TimeoutSec = 120
    )
    $r = @{ ok = $false; text = ""; error = ""; model = ""; key = 0; usage = $null }
    $keys = Get-GeminiKeys
    if ($keys.Count -eq 0) { $r.error = "GEMINI_API_KEYS not set"; return $r }
    $body = @{ contents = @( @{ parts = @( @{ text = $Prompt } ) } ); generationConfig = @{ temperature = 0.2 } } |
        ConvertTo-Json -Depth 10 -Compress
    $bytes = [System.Text.Encoding]::UTF8.GetBytes($body)
    $errs = @()
    foreach ($m in $Models) {
        $url = "https://generativelanguage.googleapis.com/v1beta/models/${m}:generateContent"
        for ($i = 0; $i -lt $keys.Count; $i++) {
            try {
                $res = Invoke-RestMethod -Uri $url -Method Post -Headers @{ "x-goog-api-key" = $keys[$i] } -Body $bytes `
                    -ContentType "application/json; charset=utf-8" -TimeoutSec $TimeoutSec -ErrorAction Stop
                $t = ($res.candidates[0].content.parts | ForEach-Object { $_.text }) -join ""
                if ($t) {
                    $r.ok = $true; $r.text = $t; $r.model = $m; $r.key = $i + 1; $r.usage = $res.usageMetadata
                    return $r
                }
                $errs += "$m key#$($i+1): empty candidate (finishReason=$($res.candidates[0].finishReason))"
            } catch {
                $code = 0
                try { $code = [int]$_.Exception.Response.StatusCode } catch {}
                $detail = ""
                if ($_.ErrorDetails -and $_.ErrorDetails.Message) {
                    try { $detail = ($_.ErrorDetails.Message | ConvertFrom-Json).error.message } catch { $detail = $_.ErrorDetails.Message }
                } else { $detail = $_.Exception.Message }
                if ($detail.Length -gt 160) { $detail = $detail.Substring(0, 160) }
                $errs += "$m key#$($i+1): HTTP $code $detail"
                if ($code -eq 404) { break }
                Start-Sleep -Milliseconds 400
            }
        }
    }
    $r.error = ($errs -join " | ")
    return $r
}
