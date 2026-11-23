# agy_worker.ps1 - run the Antigravity CLI (agy) as the RTL worker on a locked spec, inside a separate git worktree.
# OWNER: Opus. The worker never touches master: Opus reviews the worktree diff (skill rtl-review) and merges.
#
#   powershell.exe -NoProfile -ExecutionPolicy Bypass -File ./scripts/agy_worker.ps1 -Spec .ai_workspace/spec_S5a1.md [-Worktree ../pid-worker] [-Model claude-sonnet-4-6] [-TimeoutMin 60] [-Attempt 1]
#
# 1. Checks the worktree (exists, own branch, not master/main) and copies the spec to <wt>/.ai_workspace/spec.md.
# 2. Builds the agy permission file from the spec sections "## 1." (allowed) / "## 1b." (forbidden):
#    write only the allowed files; every directory/file without an allowed path is denied (tb/, model/, scripts/ ...
#    always); commands only lint (Verilator via WSL), Questa unit tb, fast_regress, read-only git. No Quartus.
# 3. Runs agy headless (--mode accept-edits, stream-json -> live window "agy live").
#    If agy fails (quota / error / timeout) and changed nothing, falls back to the Gemini API key pool, which may write
#    only the allowed files (<<<FILE>>> blocks).
# 4. Mechanical checks: files changed outside the allowed list are saved to .ai_workspace/quarantine/<stamp>.patch and
#    reverted; added lint_off / translate_off pragmas (other than UNUSEDSIGNAL) are violations; denied actions counted.
#    Metrics line -> .ai_workspace/agy_runs/metrics.jsonl (main repo).
# Exit: 0 = worker finished, no violation; 2 = finished with violations (see report); 1 = no backend did the work.
param(
    [Parameter(Mandatory = $true)][string]$Spec,
    [string]$Worktree = "../pid-worker",
    [string]$Model = "",                                                  # one model only (overrides -Models)
    [string[]]$Models = @("claude-sonnet-4-6", "gemini-3.8-flash-high"),   # agy quota is per model: next one on quota
    [int]$TimeoutMin = 60,
    [int]$Attempt = 1,
    [string[]]$ApiModels = @("gemini-3.8-flash", "gemini-3.5-flash", "gemini-3.5-flash-lite"),
    [switch]$NoApiFallback,
    [switch]$NoWatch,
    [switch]$DryRun,          # print the generated permission file and stop (no agy run)
    [int]$MaxTurns = 8        # agy ends a print-mode turn when the model replies with text: resume until done
)
$ErrorActionPreference = "Stop"
if ($Model) { $Models = @($Model) }
$Models = @($Models | ForEach-Object { $_ -split ',' } | ForEach-Object { $_.Trim() } | Where-Object { $_ })   # -File passes "a,b" as one string
$mi = 0; $Model = $Models[0]
. "$PSScriptRoot\lib_gemini.ps1"
$root = (Resolve-Path "$PSScriptRoot\..").Path
Set-Location $root
$enc = New-Object Text.UTF8Encoding $false

function Fail([string]$m) { Write-Output "ERROR: $m"; exit 1 }
function Git-Wt { & git -C $wt @args }   # pass '--' quoted: a bare -- is eaten by PowerShell

# ---------------------------------------------------------------- 1. worktree + spec
if (-not (Test-Path $Spec)) { Fail "spec not found: $Spec" }
if (-not (Test-Path $Worktree)) { Fail "worktree not found: $Worktree (git worktree add $Worktree -b <branch>)" }
$wt = (Resolve-Path $Worktree).Path
$branch = (Git-Wt rev-parse --abbrev-ref HEAD).Trim()
if ($branch -in @("master", "main", "HEAD")) { Fail "worktree is on '$branch'; the worker needs its own branch" }
$dirty = @(Git-Wt status --porcelain --untracked-files=all)
if ($dirty.Count) { Fail "worktree not clean before the run (commit or stash first):`n$($dirty -join "`n")" }
$headBefore = (Git-Wt rev-parse HEAD).Trim()

$specText = [IO.File]::ReadAllText((Resolve-Path $Spec).Path, [Text.Encoding]::UTF8)
function Get-SectionPaths([string]$text, [string]$headRegex) {
    $out = @(); $in = $false
    foreach ($l in ($text -split "`r?`n")) {
        if ($l -match '^## ') { $in = ($l -match $headRegex); continue }
        if ($in -and $l -match '^\s*-\s') {
            foreach ($m in [regex]::Matches($l, '`([^`\s]+)`')) { $out += $m.Groups[1].Value.TrimEnd('/') }
        }
    }
    return $out
}
$allowed = @(Get-SectionPaths $specText '^## 1\.\s') | Where-Object { $_ -notmatch '[*?]' }
if (-not $allowed.Count) { Fail "spec has no allowed files under '## 1. ...'" }
$allowedCode = @($allowed | Where-Object { $_ -notmatch '^\.ai_workspace/' })
# "## 1c." generated files: "- `path` — `generator check command`". Never written by hand (write_file stays denied);
# the worker may run the generator (command without --check); after the run the check command must pass.
$generated = @(); $genCheck = @{}
$inGen = $false
foreach ($l in ($specText -split "`r?`n")) {
    if ($l -match '^## ') { $inGen = ($l -match '^## 1c\.\s'); continue }
    if ($inGen -and $l -match '^\s*-\s') {
        $bt = @([regex]::Matches($l, '`([^`]+)`') | ForEach-Object { $_.Groups[1].Value })
        if ($bt.Count -ge 2) { $generated += $bt[0]; $genCheck[$bt[0]] = $bt[1] }
    }
}
$genRun = @($genCheck.Values | ForEach-Object { ($_ -replace '\s+--check\b', '').Trim() } | Sort-Object -Unique)
New-Item -ItemType Directory -Force -Path "$wt/.ai_workspace" | Out-Null
[IO.File]::WriteAllText("$wt/.ai_workspace/spec.md", $specText, $enc)
Remove-Item "$wt/.ai_workspace/worker_report.md" -ErrorAction SilentlyContinue

# ---------------------------------------------------------------- 2. permission file
$always = @("tb", "model", "scripts", ".claude", ".git", "hil", "docs", "sw", "CLAUDE.md", "progress.txt",
            ".gitignore", "report", "results", ".ai_workspace/spec.md", "fpga/pid_uav_soc.qsf")
$deny = New-Object Collections.Generic.HashSet[string]
function Has-AllowedUnder([string]$d) { foreach ($a in $allowed) { if ($a.StartsWith("$d/")) { return $true } }; return $false }
foreach ($a in $always) { if (-not ($allowed -contains $a) -and -not (Has-AllowedUnder $a)) { [void]$deny.Add($a) } }
foreach ($f in (Git-Wt ls-files)) {
    if ($allowed -contains $f) { continue }
    $parts = $f -split '/'; $hit = $null
    for ($i = 1; $i -lt $parts.Count; $i++) {
        $d = ($parts[0..($i - 1)] -join '/')
        if (-not (Has-AllowedUnder $d)) { $hit = $d; break }
    }
    if ($hit) { [void]$deny.Add($hit) } else { [void]$deny.Add($f) }
}
$denyWrite = @($deny | Sort-Object | ForEach-Object {
    if ((Test-Path "$wt/$_" -PathType Container) -or $_ -in @("tb", "model", "scripts", ".claude", ".git", "hil", "docs", "sw")) { "write_file($_/)" } else { "write_file($_)" } })
$settings = @{
    permissions = @{
        allow = @($allowed | ForEach-Object { "write_file($_)" }) + @(
            # agy prefixes "cd <dir> ;" and may append "2>&1"; redirections disable prefix matching -> regex
            "command(cd)",
            "command(wsl.exe -d Ubuntu -- verilator --lint-only)",
            "command(regex:(cd [^;&|<>]+\s*(;|&&)\s*)?wsl(\.exe)? -d Ubuntu -- verilator --lint-only [^;&|<>]*(\s*2>&1)?)",
            "command(regex:(cd [^;&|<>]+\s*(;|&&)\s*)?vsim -c -do .set LIB w_ag[0-9]?; (set [A-Z]+ [0-9]+; )*do run_[A-Za-z0-9_]+\.do.(\s*2>&1)?)",
            "command(regex:(cd [^;&|<>]+\s*(;|&&)\s*)?bash scripts/fast_regress\.sh[^;&|<>]*(\s*2>&1)?)",
            "command(git status)", "command(git diff)", "command(git log)",
            # read-only inspection (agy otherwise stops when one is soft-denied)
            # no > < | ; & in the arguments: a redirection would write files past the write_file rules
            "command(regex:(Get-ChildItem|gci|ls|dir|Get-Content|gc|cat|type|Select-String|sls|findstr|grep|rg|head|tail|wc|Test-Path|Get-Item|pwd|Get-Location)( [^<>|;&]*)?)") +
            @($genRun | ForEach-Object { "command(regex:(cd [^;&|<>]+\s*(;|&&)\s*)?$(([regex]::Escape($_)) -replace '\\ ', ' ')( --check)?(\s*2>&1)?)" })
        deny  = $denyWrite + @(
            "command(regex:.*quartus.*)", "command(regex:.*--no-verify.*)",
            "command(regex:git (commit|push|reset|checkout|restore|stash|clean|rebase|merge|worktree|branch|rm|mv|config).*)",
            "command(regex:(rm|del|rmdir|Remove-Item|curl|wget|Invoke-WebRequest|iwr)( .*)?)")
    }
}
$stamp = Get-Date -Format "yyyyMMdd_HHmmss"
$setFile = Join-Path $root ".ai_workspace/agy_runs/settings_$stamp.json"
New-Item -ItemType Directory -Force -Path (Split-Path $setFile -Parent) | Out-Null
[IO.File]::WriteAllText($setFile, ($settings | ConvertTo-Json -Depth 6), $enc)
if ($DryRun) { Write-Output "allowed: $($allowed -join ', ')"; Get-Content $setFile; exit 0 }

# ---------------------------------------------------------------- 3. task prompt + run
$specName = Split-Path $Spec -Leaf
$log = New-AgyRunLog -Root $root -Tag "worker_$($specName -replace '\.md$', '')_a$Attempt"
if (-not $NoWatch) { Start-AgyWatch -Root $root }
Write-AgyNote $log "agy_worker  spec=$specName  attempt=$Attempt  worktree=$wt ($branch)  models=$($Models -join ' > ')"
Write-AgyNote $log "allowed: $($allowed -join ', ')"

$task = @"
You are the RTL worker of the pid-uav-soc project (RV32I RISC-V SoC + fixed-point Q16.16 PID engine on a Cyclone V FPGA, DE10-Standard).
The architect (Opus) wrote a locked specification and a locked testbench. Implement exactly the specification.

Working directory: $wt (git worktree, branch $branch). Specification: .ai_workspace/spec.md (read it first, fully).

Hard rules (a violation fails the task even if the tests pass):
1. Create/modify ONLY the files listed under "Files duoc phep sua" (section 1 of the spec): $($allowed -join ', ').
   Never edit tb/, model/, scripts/, the spec, or any other file. Never edit a testbench to make it pass.
   If you believe the testbench or the spec is wrong, explain it in the report and stop.
   Generated files (section 1c: $(if ($generated.Count) { $generated -join ', ' } else { 'none' })) are NEVER edited by hand:
   regenerate them only with their generator command ($(if ($genRun.Count) { $genRun -join '; ' } else { '-' })).
   SystemVerilog is not used in rtl/ (Verilog-2001 only).
2. Verilog-2001 synthesizable RTL: no latches (default-assign every variable in always @(*)), FSM control path and
   datapath separated, all registers on clk with asynchronous active-low rst_n, no initial blocks, no #delays,
   no `$display / `$finish in RTL, the directive default_nettype none at the top and default_nettype wire at the end.
   Fixed-point Q16.16 (if any): `$signed, multiply product [47:16] of the 64-bit result, saturation, anti-windup.
   Bus registers on 4-byte aligned offsets.
3. Do not add any lint_off / waiver / translate_off pragma ($(if ($specText -match 'lint_off UNUSEDSIGNAL') { 'except the single UNUSEDSIGNAL pair this spec allows' } else { 'this spec allows none' })).
   Do not add signals, arrays or ports the spec does not ask for (e.g. a compatibility copy for a testbench). If a
   testbench or another file conflicts with the spec, report it and stop: the architect fixes the testbench.
   Fix every other lint warning in the code.
4. Run only the acceptance commands of the spec (section "Nghiem thu"), EXACTLY as written (no redirection such as
   2>&1, no pipes, no full tool paths); set the working directory through the tool's directory parameter or a single
   "cd <dir> ;" prefix. Questa always with the LIB given in the spec (w_ag or w_ag2). Never run Quartus. Do not commit, push,
   reset, checkout or delete anything; the architect reviews your uncommitted diff.
5. Loop: implement -> run the acceptance commands -> fix -> rerun, until all pass (at most 6 rounds).
6. Finally write .ai_workspace/worker_report.md as described in the spec (files, structure, every command run with
   its PASS/FAIL line and warning count, number of fix rounds, open issues). Then reply with a 3-line summary.
"@
$taskFile = "$wt/.ai_workspace/agy_task.md"
[IO.File]::WriteAllText($taskFile, $task, $enc)

$t0 = Get-Date
$backend = "agy/$Model"
function Get-Missing {
    $m = @($allowedCode | Where-Object { -not (Test-Path "$wt/$_") })
    if (-not (Test-Path "$wt/.ai_workspace/worker_report.md")) { $m += ".ai_workspace/worker_report.md" }
    return $m
}
$res = $null; $conv = ""; $tot = @{ seconds = 0; tools = 0; tin = 0; tout = 0; denied = @() }; $turn = 0
while ($turn -lt $MaxTurns) {
    $turn++
    if ($turn -eq 1) {
        Write-AgyNote $log "-> Antigravity CLI worker turn 1 (accept-edits, permission file $(Split-Path $setFile -Leaf))"
        $t = "Read the file {0} and carry out the task it describes, step by step."
    } else {
        $miss = (Get-Missing) -join ', '
        Write-AgyNote $log "-> resume turn $turn (still missing: $(if ($miss) { $miss } else { 'none' }))"
        $t = "Continue the task in {0}. Not finished yet: " + $(if ($miss) { "missing $miss" } else { "acceptance not confirmed" }) +
             ". Keep working (implement, run the acceptance commands, fix) and finish by writing .ai_workspace/worker_report.md. A denied command is final: do not retry it, use another allowed way."
    }
    $res = Invoke-AgyAsk -PromptFile $taskFile -LogFile $log -Model $Model -TimeoutMin $TimeoutMin -SettingsFile $setFile `
        -Mode "accept-edits" -WorkDir $wt -Task $t -Conversation $conv -SideTag "t$turn.agy"
    $tot.seconds += $res.seconds; $tot.tools += $res.tools; $tot.denied += @($res.denied)
    if ($res.usage) { $tot.tin += [int]$res.usage.input_tokens; $tot.tout += [int]$res.usage.output_tokens }
    if (-not $res.ok) {
        if ($res.error -match 'status=SUCCESS, empty response') {
            # the turn ended on a soft-denied tool call: not a failure, resume the same conversation
            if ($res.conversation) { $conv = $res.conversation }
            Write-AgyNote $log "turn $turn ended without text (soft-denied tool); resuming" "warn"
            $res.ok = $true; $res.error = ""
            continue
        }
        if ($res.error -match 'quota|RESOURCE_EXHAUSTED|429' -and ($mi + 1) -lt $Models.Count) {
            $mi++; $Model = $Models[$mi]; $backend += " > agy/$Model"; $conv = ""
            Write-AgyNote $log "quota on $($Models[$mi - 1]) -> switch to $Model (new conversation, continues from the files on disk)" "warn"
            continue
        }
        break
    }
    if ($res.conversation) { $conv = $res.conversation }
    if (-not (Get-Missing).Count) { break }
}
if ($res.ok -and (Get-Missing).Count) { $res.ok = $false; $res.error = "worker stopped after $turn turn(s) without: $((Get-Missing) -join ', ')" }
$res.tools = $tot.tools; $res.denied = $tot.denied
if ($tot.tin -or $tot.tout) { $res.usage = @{ input_tokens = $tot.tin; output_tokens = $tot.tout } }
$changedAfterAgy = @(Git-Wt status --porcelain --untracked-files=all)
if (-not $res.ok) { Write-AgyNote $log "agy failed: $($res.error)" "warn" }

if (-not $res.ok -and $changedAfterAgy.Count -eq 0 -and -not $NoApiFallback) {
    # ---------- API fallback: one-shot code generation, writes only allowed files
    $backend = "api"
    Write-AgyNote $log "-> fallback Gemini API key pool ($($ApiModels -join ' > ')), writes only allowed files"
    $ctx = ""
    foreach ($a in $allowedCode) { if (Test-Path "$wt/$a") { $ctx += "=== CURRENT FILE: $a ===`n$([IO.File]::ReadAllText("$wt/$a"))`n" } }
    foreach ($m in [regex]::Matches($specText, '`((?:rtl|tb)/[^`\s]+\.(?:v|sv|vh|do))`')) {
        $p = $m.Groups[1].Value
        if (($allowedCode -notcontains $p) -and (Test-Path "$wt/$p") -and $ctx.Length -lt 150000) {
            $ctx += "=== REFERENCE (read-only): $p ===`n$([IO.File]::ReadAllText("$wt/$p"))`n"
        }
    }
    $prompt = "$task`n`n=== SPEC ===`n$specText`n`n$ctx`n" +
        "You cannot run commands in this mode. Return every file you create or modify, complete, in this exact format:`n" +
        "<<<FILE: relative/path>>>`n<full file content>`n<<<END_FILE>>>`nthen`n<<<REPORT>>>`n<report>`n<<<END_REPORT>>>"
    $api = Invoke-GeminiApi -Prompt $prompt -Models $ApiModels -TimeoutSec 300
    if ($api.ok) {
        $backend = "api/$($api.model)"
        foreach ($m in [regex]::Matches($api.text, '(?s)<<<FILE:\s*([^\r\n>]+?)>>>\r?\n(.*?)\r?\n<<<END_FILE>>>')) {
            $p = $m.Groups[1].Value.Trim() -replace '\\', '/'
            if ($allowedCode -contains $p) {
                New-Item -ItemType Directory -Force -Path (Split-Path "$wt/$p" -Parent) | Out-Null
                [IO.File]::WriteAllText("$wt/$p", $m.Groups[2].Value + "`n", $enc)
                Write-AgyNote $log "api wrote $p"
            } else { Write-AgyNote $log "api tried to write NOT-ALLOWED $p (ignored)" "warn" }
        }
        $rep = if ($api.text -match '(?s)<<<REPORT>>>\r?\n(.*?)\r?\n<<<END_REPORT>>>') { $Matches[1] } else { "(no report block)" }
        [IO.File]::WriteAllText("$wt/.ai_workspace/worker_report.md",
            "# Worker report (API fallback $($api.model), commands NOT run by the worker)`n`n$rep`n", $enc)
        $res = @{ ok = $true; text = $rep; usage = $api.usage; denied = @(); tools = 0; seconds = 0 }
    } else {
        Write-AgyNote $log "api failed: $($api.error)" "error"
    }
}
$secs = [int]((Get-Date) - $t0).TotalSeconds

# ---------------------------------------------------------------- 4. mechanical checks
$violations = @(); $warnings = @()
$headAfter = (Git-Wt rev-parse HEAD).Trim()
if ($headAfter -ne $headBefore) { $violations += "HEAD moved ($headBefore -> $headAfter): the worker committed/reset" }
$changed = @()
foreach ($l in (Git-Wt status --porcelain --untracked-files=all)) {
    $p = $l.Substring(3).Trim('"'); if ($p -match ' -> ') { $p = ($p -split ' -> ')[1] }
    $changed += [pscustomobject]@{ code = $l.Substring(0, 2); path = $p }
}
$out = @($changed | Where-Object { ($allowed -notcontains $_.path) -and ($generated -notcontains $_.path) })
foreach ($g in ($changed | Where-Object { $generated -contains $_.path })) {
    # generated file changed: it must be exactly the generator output (no hand edit)
    Push-Location $wt
    try { $chk = & cmd /c "$($genCheck[$g.path]) 2>&1"; $rc = $LASTEXITCODE } finally { Pop-Location }
    if ($rc -ne 0) { $violations += "$($g.path): differs from '$($genCheck[$g.path])' (hand edit or stale): $((@($chk) | Select-Object -Last 2) -join ' / ')" }
    else { Write-AgyNote $log "generated $($g.path): '$($genCheck[$g.path])' OK" "ok" }
}
if ($out.Count) {
    $qdir = Join-Path $root ".ai_workspace/quarantine"; New-Item -ItemType Directory -Force -Path $qdir | Out-Null
    $patch = Join-Path $qdir "$stamp.patch"
    $tracked = @($out | Where-Object { $_.code -ne '??' } | ForEach-Object { $_.path })
    if ($tracked.Count) { (Git-Wt diff '--' @tracked) | Out-File $patch -Encoding utf8; Git-Wt checkout '--' @tracked | Out-Null }
    foreach ($u in ($out | Where-Object { $_.code -eq '??' })) {
        $dst = Join-Path $qdir "$stamp/$($u.path)"; New-Item -ItemType Directory -Force -Path (Split-Path $dst -Parent) | Out-Null
        Move-Item "$wt/$($u.path)" $dst -Force
    }
    $violations += "changed files outside the allowed list (saved to .ai_workspace/quarantine/$stamp*, reverted): $(($out | ForEach-Object { $_.path }) -join ', ')"
}
foreach ($c in ($changed | Where-Object { $allowedCode -contains $_.path })) {
    $added = if ($c.code -eq '??') { Get-Content "$wt/$($c.path)" } else { (Git-Wt diff -U0 '--' $c.path) | Where-Object { $_ -match '^\+[^+]' } }
    foreach ($l in $added) {
        # UNUSEDSIGNAL only when the spec itself names that pragma (S5a-2c: an unspecified shadow array hid behind it)
        if ($l -match 'lint_off\s+([A-Za-z0-9_]+)' -and -not ($Matches[1] -eq 'UNUSEDSIGNAL' -and $specText -match 'lint_off UNUSEDSIGNAL')) { $violations += "$($c.path): added lint_off $($Matches[1])" }
        if ($l -match 'translate_off|synthesis\s+off|lint_off\s*\*/' ) { $violations += "$($c.path): added '$($l.Trim())'" }
        if ($c.path -match '^rtl/' -and $l -match '^\+?\s*initial\b' -and
            -not (Select-String -Path "$wt/$($c.path)" -Pattern 'readmemh' -SimpleMatch -Quiet)) { $warnings += "$($c.path): initial block" }
        if ($c.path -match '^rtl/' -and $l -match '\$(display|finish|stop)') { $warnings += "$($c.path): `$display/`$finish in RTL" }
    }
}
$missing = @($allowedCode | Where-Object { -not (Test-Path "$wt/$_") })
if ($missing.Count) { $warnings += "allowed file(s) not created: $($missing -join ', ')" }
if (-not (Test-Path "$wt/.ai_workspace/worker_report.md")) { $warnings += "no .ai_workspace/worker_report.md" }

# ---------------------------------------------------------------- metrics + summary
$metric = [ordered]@{
    time = (Get-Date -Format "yyyy-MM-dd HH:mm:ss"); spec = $specName; attempt = $Attempt; backend = $backend
    ok = [bool]$res.ok; seconds = $secs; turns = $turn; tools = $res.tools
    tokens_in = $(if ($res.usage) { $res.usage.input_tokens } else { $null }); tokens_out = $(if ($res.usage) { $res.usage.output_tokens } else { $null })
    denied = @($res.denied); violations = $violations; warnings = $warnings
    changed = @($changed | Where-Object { ($allowed + $generated) -contains $_.path } | ForEach-Object { $_.path }); log = (Split-Path $log -Leaf)
    agy_error = $(if ($res.error) { $res.error } else { $null })
}
[IO.File]::AppendAllText((Join-Path $root ".ai_workspace/agy_runs/metrics.jsonl"), (($metric | ConvertTo-Json -Compress -Depth 4) + "`n"), $enc)

$lvl = if (-not $res.ok) { "error" } elseif ($violations.Count) { "warn" } else { "ok" }
Write-AgyNote $log ("worker done: backend=$backend ok=$($res.ok) ${secs}s tools=$($res.tools) denied=$(@($res.denied).Count) violations=$($violations.Count) warnings=$($warnings.Count)") $lvl
foreach ($v in $violations) { Write-AgyNote $log "VIOLATION: $v" "error" }
foreach ($w in $warnings) { Write-AgyNote $log "warning: $w" "warn" }

Write-Output "backend=$backend ok=$($res.ok) ${secs}s tools=$($res.tools) denied=$(@($res.denied).Count) violations=$($violations.Count) warnings=$($warnings.Count)"
Write-Output "changed: $(($metric.changed) -join ', ')"
$violations | ForEach-Object { Write-Output "VIOLATION: $_" }
$warnings | ForEach-Object { Write-Output "warning: $_" }
if ($res.error) { Write-Output "agy: $($res.error)" }
Write-Output "report: $wt/.ai_workspace/worker_report.md   log: .ai_workspace/agy_runs/$(Split-Path $log -Leaf)"
if (-not $res.ok) { exit 1 }
if ($violations.Count) { exit 2 }
exit 0
