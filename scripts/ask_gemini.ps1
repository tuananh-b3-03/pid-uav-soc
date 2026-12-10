# ask_gemini.ps1 - read-only question bridge for Opus: Antigravity CLI (agy) first, Gemini API key pool on failure.
#
#   powershell.exe -NoProfile -ExecutionPolicy Bypass -File ./scripts/ask_gemini.ps1 -Question "..." -Attach a.rpt,b.log
#   powershell.exe -NoProfile -ExecutionPolicy Bypass -File ./scripts/ask_gemini.ps1 -QuestionFile .ai_workspace/q.md -Attach rtl/x.v
#
# Result: -Out (default .ai_workspace/gemini_out.md); one status line on stdout; exit 0 = answer written, 1 = all backends failed.
# agy runs with scripts/agy_readonly.json (deny write_file / command) and reads the attachments itself.
# The API path inlines the attachments with line numbers, each capped at -MaxKB (head + tail kept).
param(
    [string]$Question,
    [string]$QuestionFile,
    [string[]]$Attach = @(),
    [string]$Out = ".ai_workspace/gemini_out.md",
    [ValidateSet("auto", "agy", "api")][string]$Backend = "auto",
    [string]$AgyModel = "gemini-3.8-flash-high",
    [string]$ApiModel = "gemini-3.5-flash-lite",
    [string[]]$ApiFallbackModels = @("gemini-3.8-flash", "gemini-3.5-flash"),
    [int]$MaxKB = 300,
    [int]$TimeoutMin = 10,
    [switch]$NoWatch          # do not open the "agy live" watcher window
)
$ErrorActionPreference = "Stop"
. "$PSScriptRoot\lib_gemini.ps1"
$root = (Resolve-Path "$PSScriptRoot\..").Path
Set-Location $root

if ($QuestionFile) { $Question = Get-Content $QuestionFile -Raw -Encoding UTF8 }
if (-not $Question -or -not $Question.Trim()) { Write-Output "ERROR: give -Question or -QuestionFile"; exit 1 }

# -File passes "a,b" as one string: split on commas.
$files = @()
foreach ($a in $Attach) {
    foreach ($p in ($a -split ",")) {
        $p = $p.Trim(); if (-not $p) { continue }
        if (-not (Test-Path $p -PathType Leaf)) { Write-Output "ERROR: attachment not found: $p"; exit 1 }
        $files += (Resolve-Path $p).Path
    }
}
function Get-RelPath([string]$full) {
    if ($full.StartsWith($root, [StringComparison]::OrdinalIgnoreCase)) { return $full.Substring($root.Length + 1) -replace "\\", "/" }
    return $full
}

$rules = @"
You are a read-only analysis assistant for an FPGA/SoC project (RISC-V SoC, Verilog, Quartus, Questa, Verilator).
Rules:
- Answer the QUESTION using only the attached files. Do not modify files or run commands.
- Back every factual claim with evidence as path:line (or a short verbatim quote). Never invent numbers.
- If the files do not contain the answer, say "NOT FOUND IN FILES" and what is missing.
- Be concise (under 500 words unless the question asks for more). Answer in the language of the question.
"@

$OutAbs = if ([IO.Path]::IsPathRooted($Out)) { $Out } else { Join-Path $root $Out }
New-Item -ItemType Directory -Force -Path (Split-Path $OutAbs -Parent) | Out-Null
$t0 = Get-Date
$res = $null; $used = ""; $notes = @()
$log = New-AgyRunLog -Root $root -Tag "ask"
if (-not $NoWatch) { Start-AgyWatch -Root $root }
$qLine = ($Question.Trim() -split "`n")[0]
Write-AgyNote $log "ask_gemini  backend=$Backend  files=$($files.Count)  Q: $($qLine.Substring(0, [Math]::Min(120, $qLine.Length)))"

# ---------- 1) Antigravity CLI ----------
if ($Backend -ne "api") {
    $stamp = Get-Date -Format "yyyyMMdd_HHmmss_fff"
    $pf = Join-Path $root ".ai_workspace/ask_$stamp.prompt.md"
    # agy's read_file rejects non-UTF-8 files (Quartus .rpt contains Latin-1 bytes such as 0xB0): give it a UTF-8 copy
    $agyFiles = @()
    $strict = New-Object Text.UTF8Encoding($false, $true)
    foreach ($f in $files) {
        $b = [IO.File]::ReadAllBytes($f)
        try { [void]$strict.GetString($b); $agyFiles += $f }
        catch {
            $cdir = Join-Path $root ".ai_workspace/agy_attach"
            New-Item -ItemType Directory -Force -Path $cdir | Out-Null
            $copy = Join-Path $cdir ([IO.Path]::GetFileName($f))
            [IO.File]::WriteAllText($copy, [Text.Encoding]::GetEncoding(1252).GetString($b), (New-Object Text.UTF8Encoding $false))
            $agyFiles += $copy
            Write-AgyNote $log "$(Get-RelPath $f) is not UTF-8 -> agy reads UTF-8 copy $(Get-RelPath $copy)"
        }
    }
    $list = if ($agyFiles.Count) { ($agyFiles | ForEach-Object { "- $_" }) -join "`n" } else { "(none)" }
    $agyPrompt = "$rules`nRead these files with your file-reading tools (large files: read the parts you need):`n$list`n`nQUESTION:`n$Question`n"
    [IO.File]::WriteAllText($pf, $agyPrompt, (New-Object Text.UTF8Encoding $false))
    $dirs = @($files | ForEach-Object { Split-Path $_ -Parent } |
        Where-Object { -not $_.StartsWith($root, [StringComparison]::OrdinalIgnoreCase) } | Sort-Object -Unique)
    Write-AgyNote $log "-> Antigravity CLI ($AgyModel, read-only settings)"
    $res = Invoke-AgyAsk -PromptFile $pf -LogFile $log -Model $AgyModel -TimeoutMin $TimeoutMin `
        -SettingsFile "$PSScriptRoot\agy_readonly.json" -AddDirs $dirs -WorkDir $root
    Remove-Item $pf -ErrorAction SilentlyContinue
    if ($res.ok) {
        $used = "agy/$AgyModel"
        if ($res.denied.Count) { $notes += "agy tried denied actions: $($res.denied -join ', ')" }
    } else {
        $notes += "agy failed -> $($res.error)"
        Write-AgyNote $log "agy failed: $($res.error)" "warn"
        if ($Backend -eq "agy") { $res = $null }
    }
}

# ---------- 2) Gemini API key pool ----------
if ((-not $res -or -not $res.ok) -and $Backend -ne "agy") {
    $capB = $MaxKB * 1024
    $sb = New-Object Text.StringBuilder
    [void]$sb.AppendLine($rules)
    foreach ($f in $files) {
        $lines = [IO.File]::ReadAllLines($f)
        $numbered = New-Object Collections.Generic.List[string]
        for ($i = 0; $i -lt $lines.Length; $i++) { $numbered.Add("$($i + 1): $($lines[$i])") }
        $total = ($numbered | Measure-Object -Property Length -Sum).Sum + $numbered.Count
        $body = ""
        if ($total -le $capB) { $body = $numbered -join "`n" }
        else {
            # keep head and tail (reports summarise at the top, logs fail at the bottom)
            $half = [int]($capB / 2); $acc = 0; $h = 0
            while ($h -lt $numbered.Count -and $acc + $numbered[$h].Length -lt $half) { $acc += $numbered[$h].Length + 1; $h++ }
            if ($h -lt 1) { $h = 1 }
            $acc = 0; $tl = $numbered.Count
            while ($tl -gt $h -and $acc + $numbered[$tl - 1].Length -lt $half) { $tl--; $acc += $numbered[$tl].Length + 1 }
            if ($tl -ge $numbered.Count) { $tl = $numbered.Count - 1 }
            $body = ($numbered[0..($h - 1)] -join "`n") + "`n... [TRUNCATED lines $($h + 1)-$tl of $($numbered.Count)] ...`n" +
                    ($numbered[$tl..($numbered.Count - 1)] -join "`n")
            $notes += "$(Get-RelPath $f): truncated to $MaxKB KB (lines $($h + 1)-$tl dropped)"
        }
        [void]$sb.AppendLine("=== FILE: $(Get-RelPath $f) ($($lines.Length) lines) ===")
        [void]$sb.AppendLine($body)
    }
    [void]$sb.AppendLine("`nQUESTION:`n$Question")
    Write-AgyNote $log "-> Gemini API key pool ($ApiModel first), prompt $([math]::Round($sb.Length / 1024)) KB"
    $api = Invoke-GeminiApi -Prompt $sb.ToString() -Models (@($ApiModel) + $ApiFallbackModels)
    if ($api.ok) { $res = $api; $used = "api/$($api.model) key#$($api.key)" }
    else { $notes += "api failed -> $($api.error)"; $res = $api }
}

$secs = [int]((Get-Date) - $t0).TotalSeconds
$fileList = if ($files.Count) { ($files | ForEach-Object { Get-RelPath $_ }) -join ", " } else { "(none)" }
$qShort = ($Question.Trim() -split "`n")[0]; if ($qShort.Length -gt 200) { $qShort = $qShort.Substring(0, 200) + "..." }
$hdr = "<!-- ask_gemini | backend=$(if ($used) { $used } else { 'NONE' }) | $(Get-Date -Format 'yyyy-MM-dd HH:mm:ss') | ${secs}s -->`n" +
       "**Q:** $qShort`n`n**Files:** $fileList`n"
if ($notes.Count) { $hdr += "`n**Notes:**`n" + (($notes | ForEach-Object { "- $_" }) -join "`n") + "`n" }

if ($res -and $res.ok) {
    [IO.File]::WriteAllText($OutAbs, "$hdr`n---`n`n$($res.text.Trim())`n", (New-Object Text.UTF8Encoding $false))
    Write-AgyNote $log "OK $used ${secs}s -> $Out ($($res.text.Length) chars)" "ok"
    Write-Output "OK backend=$used ${secs}s -> $Out ($($res.text.Length) chars)$(if ($notes.Count) { ' [notes in header]' })"
    exit 0
}
[IO.File]::WriteAllText($OutAbs, "$hdr`n---`n`nFAILED: no backend answered.`n", (New-Object Text.UTF8Encoding $false))
Write-AgyNote $log "FAIL ${secs}s: $($notes -join ' | ')" "error"
Write-Output "FAIL ${secs}s -> $Out"
$notes | ForEach-Object { Write-Output "  $_" }
exit 1
