# Stop Hook: Chi nhac toi da 1 lan (tranh vong lap vo han khi cho subagent)
$rawInput = [Console]::In.ReadToEnd()
if ($rawInput) {
    try {
        $data = $rawInput | ConvertFrom-Json
        if ($data.stop_hook_active -eq $true) {
            exit 0
        }
    } catch {}
}

$status = git status --porcelain 2>$null
if (-not $status) {
    exit 0
}

$hasCodeChanges = $status | Where-Object { $_ -match '\.(v|sv|vh|c|h|py|ps1|md)$' -and $_ -notmatch 'progress\.txt' }
$hasProgressUpdate = $status | Where-Object { $_ -match 'progress\.txt' }

if ($hasCodeChanges -and -not $hasProgressUpdate) {
    [Console]::Error.WriteLine("[Stop Hook] Co thay doi ma nguon chua cap nhat progress.txt va git commit. Neu dang cho subagent/test thi bo qua va dung luot; neu da xong thi cap nhat progress.txt va commit.")
    exit 2
}

if ($status) {
    [Console]::Error.WriteLine("[Stop Hook] Con thay doi chua git commit. Neu dang cho subagent/test thi bo qua; neu da xong thi chay git commit.")
    exit 2
}

exit 0
