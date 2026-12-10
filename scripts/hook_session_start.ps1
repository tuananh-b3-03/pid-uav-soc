# SessionStart hook: inject recent progress into the new session.
# PowerShell 5.1 reads files as ANSI and writes the console in the OEM code page by default -> Vietnamese text
# arrived garbled; force UTF-8 both ways. Only the last 6 entries: older ones live in progress.txt / docs/decisions.md.
[Console]::OutputEncoding = [System.Text.Encoding]::UTF8
$OutputEncoding = [System.Text.Encoding]::UTF8

Write-Output "=== AUTO-CONTEXT: TIEN DO GAN NHAT (progress.txt, 6 muc cuoi) ==="
if (Test-Path "progress.txt") {
    Get-Content "progress.txt" -Encoding UTF8 -Tail 6
} else {
    Write-Output "Chua co progress.txt"
}

Write-Output "`n=== AUTO-CONTEXT: 5 COMMIT GAN NHAT ==="
git log -n 5 --oneline 2>$null

Write-Output "`n=== AUTO-CONTEXT: TRANG THAI FILE ==="
git status -s 2>$null
