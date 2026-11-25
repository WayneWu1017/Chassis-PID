# 用法：每次開新的 PowerShell 先在專案根目錄執行
#   . .\scripts\dev.ps1
# 只在「目前這個工作階段」把 MSYS2 UCRT64（g++、cmake、ninja）加到 PATH 最前面，
# 不會修改系統或使用者的 PATH。

$msysBin = "C:\msys64\ucrt64\bin"

if (-not (Test-Path $msysBin)) {
    Write-Warning "找不到 $msysBin，請先依 README 安裝 MSYS2 與 UCRT64 工具鏈。"
    return
}

# 已經加過就不重複加
if (-not (($env:Path -split ';') -contains $msysBin)) {
    $env:Path = "$msysBin;" + $env:Path
}

Write-Host "已把 $msysBin 加入本工作階段的 PATH。"
