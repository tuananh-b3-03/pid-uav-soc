param (
    [string]$SimTool = "iverilog",
    [string]$TestbenchFile = "",
    [string]$RtlFiles = "",
    [string]$TopModule = ""
)

$LogFile = ".ai_workspace/harness_test.log"
"=== HARDWARE VERIFICATION HARNESS LOG ($(Get-Date)) ===" | Set-Content -Path $LogFile -Encoding UTF8

if ($SimTool -eq "iverilog") {
    Write-Host "🧪 [Harness] Đang biên dịch và mô phỏng bằng Icarus Verilog..." -ForegroundColor Cyan
    Invoke-Expression "iverilog -g2012 -o .ai_workspace/sim.out $RtlFiles $TestbenchFile 2>&1" | Add-Content -Path $LogFile
    if ($LASTEXITCODE -eq 0) {
        vvp .ai_workspace/sim.out 2>&1 | Add-Content -Path $LogFile
    } else {
        "❌ [COMPILE ERROR] Lỗi cú pháp Verilog khi biên dịch bằng iverilog!" | Add-Content -Path $LogFile
    }
}
elseif ($SimTool -eq "modelsim") {
    Write-Host "🧪 [Harness] Đang chạy mô phỏng Batch Mode trên ModelSim..." -ForegroundColor Cyan
    if (-not (Test-Path "work")) { vlib work | Out-Null }
    Invoke-Expression "vlog $RtlFiles $TestbenchFile 2>&1" | Add-Content -Path $LogFile
    if ($LASTEXITCODE -eq 0) {
        vsim -c -do "run -all; quit -f" "work.$TopModule" 2>&1 | Add-Content -Path $LogFile
    }
}
elseif ($SimTool -eq "verilator") {
    # Lint toàn SoC bằng Verilator trong WSL (scripts/lint_verilator.sh). -RtlFiles: tên file mới, ngăn bằng dấu phẩy -> --strict
    Write-Host "🧪 [Harness] Đang lint toàn SoC bằng Verilator (WSL)..." -ForegroundColor Cyan
    $env:MSYS_NO_PATHCONV = "1"
    $lintArgs = @("-d", "Ubuntu", "--", "bash", "/mnt/d/Pre-thesis/Week1/pid-uav-soc/scripts/lint_verilator.sh")
    if ($RtlFiles -ne "") { $lintArgs += @("--strict", $RtlFiles) }
    (& wsl.exe @lintArgs 2>&1) -replace "`0", "" | Add-Content -Path $LogFile
}
elseif ($SimTool -eq "fast") {
    # Hồi quy nhanh ~30 s (D46): lint Verilator + tb SoC trên Verilator + HIL E1-E4 trên Verilator so với Golden.
    # -RtlFiles: file mới của bước (ngăn bằng dấu phẩy) -> lint --strict. Bash của Git (không phải bash của WSL).
    Write-Host "🧪 [Harness] Hồi quy nhanh (scripts/fast_regress.sh)..." -ForegroundColor Cyan
    $gitBash = $null
    $d = Split-Path (Get-Command git).Source
    while ($d -and -not $gitBash) {                       # git.exe may sit in <Git>\cmd, <Git>\bin or <Git>\ucrt64\bin
        if (Test-Path (Join-Path $d "bin\bash.exe")) { $gitBash = Join-Path $d "bin\bash.exe" }
        $d = Split-Path $d
    }
    if (-not $gitBash) { throw "Không tìm thấy bash.exe của Git" }
    $fastArgs = @("scripts/fast_regress.sh")
    if ($RtlFiles -ne "") { $fastArgs += @("--strict", $RtlFiles) }
    (& $gitBash @fastArgs 2>&1) | Add-Content -Path $LogFile
}
elseif ($SimTool -eq "quartus") {
    Write-Host "🧪 [Harness] Đang kiểm tra tổng hợp mạch bằng Quartus..." -ForegroundColor Cyan
    quartus_map --read_settings_files=on --write_settings_files=off $TopModule -c $TopModule --analysis_and_elaboration 2>&1 | Add-Content -Path $LogFile
}

Get-Content -Path $LogFile | Select-Object -Last 35
