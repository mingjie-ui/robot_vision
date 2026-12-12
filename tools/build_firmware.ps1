<#
build_firmware.ps1 —— 编译（可选烧录）ESP32 固件

    # 只编译
    .\tools\build_firmware.ps1

    # 编译 + 烧录到 COM5
    .\tools\build_firmware.ps1 -Port COM5

    # 只看串口日志
    .\tools\build_firmware.ps1 -Monitor COM5
#>
param(
    [string]$Port = "",
    [string]$Monitor = "",
    [string]$Fqbn = "esp32:esp32:esp32s3:FlashSize=16M,PSRAM=opi,PartitionScheme=custom,CDCOnBoot=cdc"
)

$ErrorActionPreference = "Stop"

# arduino-cli 位置：环境变量 > PATH > 常见安装路径。换机器时不用改脚本。
$cli = $env:ARDUINO_CLI
if (-not $cli -or -not (Test-Path $cli)) {
    $cmd = Get-Command arduino-cli -ErrorAction SilentlyContinue
    if ($cmd) {
        $cli = $cmd.Source
    } elseif (Test-Path "C:\arduino-cli\arduino-cli.exe") {
        $cli = "C:\arduino-cli\arduino-cli.exe"
    } else {
        throw "找不到 arduino-cli：装好后加入 PATH，或设置环境变量 ARDUINO_CLI"
    }
}
$root = Split-Path -Parent $PSScriptRoot
$sketch = Join-Path $root "esp32\zone2_nav"
$out = Join-Path $root "esp32\build"

if ($Monitor) {
    & $cli monitor -p $Monitor -c baudrate=115200
    exit $LASTEXITCODE
}

Write-Host "编译：$Fqbn" -ForegroundColor Cyan
& $cli compile --fqbn $Fqbn --output-dir $out $sketch
if ($LASTEXITCODE -ne 0) { throw "编译失败" }

Write-Host "产物：$out" -ForegroundColor Green
Get-ChildItem $out | Select-Object Name, @{n = 'KB'; e = { [math]::Round($_.Length / 1KB) } }

if ($Port) {
    Write-Host "烧录到 $Port" -ForegroundColor Cyan
    & $cli upload --fqbn $Fqbn -p $Port --input-dir $out $sketch
    if ($LASTEXITCODE -ne 0) { throw "烧录失败（板子可能没进下载模式：按住 BOOT 再点 RESET）" }
    Write-Host "完成。看日志：.\tools\build_firmware.ps1 -Monitor $Port" -ForegroundColor Green
}
