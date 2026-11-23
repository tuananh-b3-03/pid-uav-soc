param (
    [Parameter(Mandatory=$true)]
    [ValidateSet("scan", "math", "code")]
    [string]$Role,
    [string]$TargetDir = "."
)

$rawGemini  = [Environment]::GetEnvironmentVariable("GEMINI_API_KEYS", "User")
if (-not $rawGemini) { $rawGemini = [Environment]::GetEnvironmentVariable("GEMINI_API_KEY", "User") }
$GeminiKeys = $rawGemini -split "," | ForEach-Object { $_.Trim() } | Where-Object { $_ -ne "" }
$GroqKey    = [Environment]::GetEnvironmentVariable("GROQ_API_KEY", "User")
$OrKey      = [Environment]::GetEnvironmentVariable("OPENROUTER_API_KEY", "User")

New-Item -ItemType Directory -Force -Path ".ai_workspace" | Out-Null
$ExcludeRegex = "\\(\.venv|venv|env|__pycache__|node_modules|\.git|\.ai_workspace|\.claude|db|incremental_db|simulation|work|output_files)\\"

function Call-OpenAICompat([string]$Url, [string]$Key, [string]$Model, [string]$Prompt, [string]$Label) {
    $headers = @{
        "Authorization" = "Bearer $Key"
        "HTTP-Referer"  = "https://github.com/pid-uav-soc"
        "X-Title"       = "UAV SoC Router"
    }
    $body = @{
        model       = $Model
        messages    = @( @{ role = "user"; content = $Prompt } )
        temperature = 0.15
    } | ConvertTo-Json -Depth 10 -Compress
    $bytes = [System.Text.Encoding]::UTF8.GetBytes($body)
    Write-Host "   -> [$Label] Gọi $Model ($([math]::Round($bytes.Length/1024, 1)) KB)..." -ForegroundColor DarkGray
    $res = Invoke-RestMethod -Uri $Url -Method Post -Headers $headers -Body $bytes -ContentType "application/json; charset=utf-8" -TimeoutSec 90 -ErrorAction Stop
    return $res.choices[0].message.content
}

function Call-GeminiPool([string]$Prompt) {
    $models = @("gemini-3.5-flash-lite", "gemini-4-hydrogen", "gemini-3.8-flash", "gemini-3.5-flash")
    $body = @{ contents = @( @{ parts = @( @{ text = $Prompt } ) } ) } | ConvertTo-Json -Depth 10 -Compress
    $bytes = [System.Text.Encoding]::UTF8.GetBytes($body)

    foreach ($m in $models) {
        $url = "https://generativelanguage.googleapis.com/v1beta/models/${m}:generateContent"
        for ($i = 0; $i -lt $GeminiKeys.Count; $i++) {
            try {
                Write-Host "   -> [Gemini] Thử $m (Key #$($i+1))..." -ForegroundColor DarkGray
                $res = Invoke-RestMethod -Uri $url -Method Post -Headers @{ "x-goog-api-key" = $GeminiKeys[$i] } -Body $bytes -ContentType "application/json; charset=utf-8" -TimeoutSec 60 -ErrorAction Stop
                if ($res.candidates[0].content.parts[0].text) {
                    Write-Host "   ✅ Thành công: Gemini [$m]" -ForegroundColor Green
                    return $res.candidates[0].content.parts[0].text
                }
            } catch { Start-Sleep -Milliseconds 400 }
        }
    }
    return $null
}

# ROLE 1: SCAN (Ưu tiên Gemini -> OpenRouter)
if ($Role -eq "scan") {
    Write-Host "🔍 [SCANNER] Quét mã nguồn dự án..." -ForegroundColor Cyan
    $validExts = @(".v", ".sv", ".vh", ".c", ".h", ".py", ".md")
    $files = Get-ChildItem -Path $TargetDir -Recurse -File -ErrorAction SilentlyContinue |
        Where-Object { ($validExts -contains $_.Extension.ToLower()) -and ($_.Length -lt 120KB) -and ($_.FullName -notmatch $ExcludeRegex) } |
        Sort-Object { switch ($_.Extension.ToLower()) { ".v" {1} ".sv" {1} ".vh" {2} ".c" {3} ".h" {3} default {4} } } |
        Select-Object -First 40

    $filesInfo = $files | ForEach-Object {
        $rel = $_.FullName.Substring((Get-Location).Path.Length + 1)
        $head = (Get-Content $_.FullName -TotalCount 35 -ErrorAction SilentlyContinue) -join "`n"
        "=== FILE: $rel ===`n$head`n"
    } | Out-String

    $prompt = "Bạn là Senior FPGA/SoC Engineer. Tóm tắt ngắn gọn (dưới 400 từ) kiến trúc dự án pid-uav-soc gồm: 1) Danh sách module Verilog/Bus/PID, 2) Register Map & chuẩn Q16.16, 3) Firmware C & Testbench:`n$filesInfo"

    $out = Call-GeminiPool -Prompt $prompt
    if (-not $out -and $OrKey) {
        $out = Call-OpenAICompat -Url "https://openrouter.ai/api/v1/chat/completions" -Key $OrKey -Model "openrouter/free" -Prompt $prompt -Label "OpenRouter"
    }
    if (-not $out) { throw "❌ Không thể kết nối Scanner (Gemini/OpenRouter)." }

    $out | Set-Content ".ai_workspace/context_summary.md" -Encoding UTF8
    Write-Host "✅ Đã cập nhật .ai_workspace/context_summary.md!" -ForegroundColor Green
}

# ROLE 2: MATH / FSM (Ưu tiên DeepSeek qua OpenRouter -> Groq -> Gemini)
elseif ($Role -eq "math") {
    Write-Host "🧮 [MATH/FSM] Phân tích Q16.16 & FSM..." -ForegroundColor Magenta
    if (-not (Test-Path ".ai_workspace/math_request.md")) {
        Write-Host "❌ Chưa có file .ai_workspace/math_request.md từ Opus!" -ForegroundColor Red; exit 1
    }
    $req = Get-Content ".ai_workspace/math_request.md" -Raw -Encoding UTF8
    $prompt = "Bạn là chuyên gia DSP/FPGA. Hãy tính toán chính xác định dạng Fixed-Point Q16.16, độ rộng bit trung gian, điều kiện chống tràn (saturation), và bảng chuyển trạng thái FSM cho yêu cầu sau. Trả về ngắn gọn, rõ công thức bit-slice Verilog:`n$req"

    $out = $null
    if ($OrKey) {
        foreach ($m in @("deepseek/deepseek-r1:free", "deepseek/deepseek-chat-v3-0324:free", "openrouter/free")) {
            try { $out = Call-OpenAICompat -Url "https://openrouter.ai/api/v1/chat/completions" -Key $OrKey -Model $m -Prompt $prompt -Label "OpenRouter"; break } catch {}
        }
    }
    if (-not $out -and $GroqKey) {
        try { $out = Call-OpenAICompat -Url "https://api.groq.com/openai/v1/chat/completions" -Key $GroqKey -Model "openai/gpt-oss-120b" -Prompt $prompt -Label "Groq" } catch {}
    }
    if (-not $out) { $out = Call-GeminiPool -Prompt $prompt }
    if (-not $out) { throw "❌ Không thể kết nối Math/FSM Engine." }

    $out | Set-Content ".ai_workspace/math_design.md" -Encoding UTF8
    Write-Host "✅ Đã ghi thiết kế toán học vào .ai_workspace/math_design.md!" -ForegroundColor Green
}

# ROLE 3: CODE (Ưu tiên Groq Qwen3.8 -> OpenRouter -> Gemini)
elseif ($Role -eq "code") {
    Write-Host "⚡ [CODER] Sinh mã Verilog-2001 & C từ Spec..." -ForegroundColor Yellow
    if (-not (Test-Path ".ai_workspace/spec.md")) {
        Write-Host "❌ Chưa có file .ai_workspace/spec.md từ Opus!" -ForegroundColor Red; exit 1
    }

    $spec = Get-Content ".ai_workspace/spec.md" -Raw -Encoding UTF8
    $math = if (Test-Path ".ai_workspace/math_design.md") { Get-Content ".ai_workspace/math_design.md" -Raw -Encoding UTF8 } else { "" }

    $validExts = @(".v", ".sv", ".vh", ".c", ".h", ".py")
    $repoCode = Get-ChildItem -Path "." -Recurse -File -ErrorAction SilentlyContinue |
        Where-Object { ($validExts -contains $_.Extension.ToLower()) -and ($_.Length -lt 100KB) -and ($_.FullName -notmatch $ExcludeRegex) -and ($spec -match [regex]::Escape($_.Name)) } |
        ForEach-Object {
            $rel = $_.FullName.Substring((Get-Location).Path.Length + 1)
            "=== CURRENT FILE: $rel ===`n$(Get-Content $_.FullName -Raw)`n"
        } | Out-String

    $prompt = @"
Bạn là Senior Verilog-2001 & Embedded C Developer. Thực thi nghiêm ngặt Spec từ Architect:
=== SPEC ===
$spec
=== THIẾT KẾ TOÁN/FSM ===
$math
=== MÃ NGUỒN LIÊN QUAN ===
$repoCode

Trả về đúng định dạng cho MỖI file tạo mới/chỉnh sửa:
<<<FILE: đường_dẫn_tương_đối>>>
toàn bộ mã nguồn hoàn chỉnh
<<<END_FILE>>>
<<<REPORT>>>
tóm tắt ngắn gọn
<<<END_REPORT>>>
"@

    $out = $null
    if ($GroqKey -and ($prompt.Length -lt 16000)) {
        foreach ($m in @("openai/gpt-oss-120b", "openai/gpt-oss-20b")) {
            try { $out = Call-OpenAICompat -Url "https://api.groq.com/openai/v1/chat/completions" -Key $GroqKey -Model $m -Prompt $prompt -Label "Groq"; break } catch {}
        }
    }
    if (-not $out -and $OrKey) {
        foreach ($m in @("qwen/qwen3-coder:free", "cohere/north-mini-code:free", "openrouter/free")) {
            try { $out = Call-OpenAICompat -Url "https://openrouter.ai/api/v1/chat/completions" -Key $OrKey -Model $m -Prompt $prompt -Label "OpenRouter"; break } catch {}
        }
    }
    if (-not $out) { $out = Call-GeminiPool -Prompt $prompt }
    if (-not $out) { throw "❌ Không thể kết nối Coder Engine." }

    $matches = [regex]::Matches($out, '(?s)<<<FILE:\s*([^\r\n>]+?)>>>\r?\n(.*?)\r?\n<<<END_FILE>>>')
    foreach ($m in $matches) {
        $p = $m.Groups[1].Value.Trim()
        $dir = Split-Path $p -Parent
        if ($dir -and -not (Test-Path $dir)) { New-Item -ItemType Directory -Force -Path $dir | Out-Null }
        $m.Groups[2].Value | Set-Content -Path $p -Encoding UTF8
        Write-Host "💾 Đã ghi file: $p" -ForegroundColor Green
    }
    if ($out -match '(?s)<<<REPORT>>>\r?\n(.*?)\r?\n<<<END_REPORT>>>') {
        $Matches[1].Trim() | Set-Content ".ai_workspace/worker_report.md" -Encoding UTF8
    }
    Write-Host "✅ Hoàn tất sinh code!" -ForegroundColor Green
}



