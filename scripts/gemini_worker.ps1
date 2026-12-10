param (
    [Parameter(Mandatory=$true)][string]$Mode,
    [string]$TargetDir = "."
)

# Lấy danh sách nhiều Key (nếu chưa có GEMINI_API_KEYS thì lấy lại GEMINI_API_KEY cũ)
$rawKeys = [Environment]::GetEnvironmentVariable("GEMINI_API_KEYS", "User")
if (-not $rawKeys) {
    $rawKeys = [Environment]::GetEnvironmentVariable("GEMINI_API_KEY", "User")
}
$ApiKeys = $rawKeys -split "," | ForEach-Object { $_.Trim() } | Where-Object { $_ -ne "" }

New-Item -ItemType Directory -Force -Path ".ai_workspace" | Out-Null

# Danh sách các model thực sự có Free Quota ổn định trên AI Studio
$ModelPool = @(
    "gemini-4-hydrogen",
    "gemini-3.8-flash",
    "gemini-3.5-flash",
    "gemini-2.5-flash"
)

function Invoke-GeminiResilient([string]$PromptText) {
    $payload = @{
        contents = @(
            @{ parts = @( @{ text = $PromptText } ) }
        )
    } | ConvertTo-Json -Depth 10 -Compress
    $bodyBytes = [System.Text.Encoding]::UTF8.GetBytes($payload)

    # Xoay vòng qua từng Model và từng API Key
    foreach ($model in $ModelPool) {
        for ($i = 0; $i -lt $ApiKeys.Count; $i++) {
            $key = $ApiKeys[$i]
            $url = "https://generativelanguage.googleapis.com/v1beta/models/${model}:generateContent?key=$key"
            try {
                Write-Host "   -> Thử [$model] với Key #$($i+1) ($([math]::Round($bodyBytes.Length/1024, 1)) KB)..." -ForegroundColor DarkGray
                $res = Invoke-RestMethod -Uri $url -Method Post -Body $bodyBytes -ContentType "application/json; charset=utf-8" -TimeoutSec 90 -ErrorAction Stop
                if ($res.candidates -and $res.candidates[0].content.parts[0].text) {
                    Write-Host "   ✅ Thành công với [$model] (Key #$($i+1))!" -ForegroundColor Green
                    return $res.candidates[0].content.parts[0].text
                }
            } catch {
                Write-Host "   ⚠️ [$model] Key #$($i+1) bận/hết lượt, chuyển tiếp..." -ForegroundColor Yellow
                Start-Sleep -Milliseconds 800
            }
        }
    }
    throw "❌ Tất cả Key và Model đều đang chạm trần Rate Limit. Đợi 60 giây rồi thử lại!"
}

$ExcludeRegex = "\\(\.venv|venv|env|__pycache__|node_modules|\.git|\.ai_workspace|\.claude|db|incremental_db|simulation|work|output_files)\\"

if ($Mode -eq "summarize") {
    Write-Host "🔍 [Worker] Đang quét cấu trúc dự án..." -ForegroundColor Cyan
    $validExts = @(".v", ".sv", ".vh", ".c", ".h", ".py", ".md")
    $projectFiles = Get-ChildItem -Path $TargetDir -Recurse -File -ErrorAction SilentlyContinue |
        Where-Object {
            ($validExts -contains $_.Extension.ToLower()) -and
            ($_.Length -lt 120KB) -and
            ($_.FullName -notmatch $ExcludeRegex)
        } | Sort-Object { 
            switch ($_.Extension.ToLower()) {
                ".v"  { 1 }
                ".sv" { 1 }
                ".vh" { 2 }
                ".c"  { 3 }
                ".h"  { 3 }
                ".py" { 4 }
                default { 5 }
            }
        } | Select-Object -First 40

    $filesInfo = $projectFiles | ForEach-Object {
        $relPath = $_.FullName.Substring((Get-Location).Path.Length + 1)
        $head = (Get-Content $_.FullName -TotalCount 35 -ErrorAction SilentlyContinue) -join "`n"
        "=== FILE: $relPath ===`n$head`n"
    } | Out-String

    $prompt = @"
Bạn là Senior FPGA/SoC Engineer. Dưới đây là danh sách các file RTL/C/Python của dự án 'pid-uav-soc':
$filesInfo

Hãy tóm tắt ngắn gọn (dưới 400 từ):
1. Cấu trúc cây thư mục và danh sách các module Verilog/SystemVerilog hiện có.
2. Bảng địa chỉ thanh ghi (Register Map) và định dạng Fixed-Point (Q16.16) đang dùng.
3. Các file C firmware, script Python và Testbench hiện có.
"@

    $summary = Invoke-GeminiResilient -PromptText $prompt
    $summary | Set-Content -Path ".ai_workspace/context_summary.md" -Encoding UTF8
    Write-Host "✅ Đã cập nhật .ai_workspace/context_summary.md!" -ForegroundColor Green
    Write-Output $summary
}
elseif ($Mode -eq "implement") {
    Write-Host "⚡ [Worker] Đang đọc Spec từ Opus và sinh code..." -ForegroundColor Yellow
    if (-not (Test-Path ".ai_workspace/spec.md")) {
        Write-Host "❌ Chưa có file .ai_workspace/spec.md từ Opus!" -ForegroundColor Red
        exit 1
    }
    $specContent = Get-Content ".ai_workspace/spec.md" -Raw -Encoding UTF8

    $validExts = @(".v", ".sv", ".vh", ".c", ".h", ".py")
    $repoCode = Get-ChildItem -Path "." -Recurse -File -ErrorAction SilentlyContinue |
        Where-Object {
            ($validExts -contains $_.Extension.ToLower()) -and
            ($_.Length -lt 100KB) -and
            ($_.FullName -notmatch $ExcludeRegex) -and
            ($specContent -match [regex]::Escape($_.Name))
        } | ForEach-Object {
            $relPath = $_.FullName.Substring((Get-Location).Path.Length + 1)
            $content = Get-Content $_.FullName -Raw -ErrorAction SilentlyContinue
            "=== CURRENT FILE: $relPath ===`n$content`n"
        } | Out-String

    $prompt = @"
Bạn là Senior Verilog RTL & Embedded C Developer. Hãy thực thi nghiêm ngặt bản thiết kế kỹ thuật (Spec) sau đây từ Architect (Opus):

=== SPEC TỪ OPUS ===
$specContent

=== MÃ NGUỒN CÁC FILE LIÊN QUAN ===
$repoCode

YÊU CẦU ĐẦU RA BẮT BUỘC:
Trả về kết quả theo đúng định dạng khối đánh dấu sau cho MỖI file bạn tạo mới hoặc chỉnh sửa (TUYỆT ĐỐI KHÔNG sửa các file nằm trong danh sách CẤM SỬA):

<<<FILE: đường_dẫn_tương_đối_của_file>>>
toàn bộ nội dung mã nguồn hoàn chỉnh của file đó (không dùng dấu ... cắt bớt)
<<<END_FILE>>>

<<<REPORT>>>
Tóm tắt ngắn gọn những thay đổi bạn vừa thực hiện.
<<<END_REPORT>>>
"@

    $responseText = Invoke-GeminiResilient -PromptText $prompt

    $filePattern = '(?s)<<<FILE:\s*([^\r\n>]+?)>>>\r?\n(.*?)\r?\n<<<END_FILE>>>'
    $matches = [regex]::Matches($responseText, $filePattern)
    foreach ($m in $matches) {
        $filePath = $m.Groups[1].Value.Trim()
        $fileCode = $m.Groups[2].Value
        $parentDir = Split-Path $filePath -Parent
        if ($parentDir -and -not (Test-Path $parentDir)) {
            New-Item -ItemType Directory -Force -Path $parentDir | Out-Null
        }
        $fileCode | Set-Content -Path $filePath -Encoding UTF8
        Write-Host "💾 Đã cập nhật file: $filePath" -ForegroundColor Green
    }

    if ($responseText -match '(?s)<<<REPORT>>>\r?\n(.*?)\r?\n<<<END_REPORT>>>') {
        $Matches[1].Trim() | Set-Content -Path ".ai_workspace/worker_report.md" -Encoding UTF8
    } else {
        $responseText | Set-Content -Path ".ai_workspace/worker_report.md" -Encoding UTF8
    }
    Write-Host "✅ Hoàn tất thực thi và đã ghi báo cáo vào .ai_workspace/worker_report.md!" -ForegroundColor Green
}
