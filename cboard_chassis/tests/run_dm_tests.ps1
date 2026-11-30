# run_dm_tests.ps1 —— 达妙 DM 帧编解码与台架判据的纯逻辑自测（不需要板子、不需要 Keil，只要 gcc）
#
#   pwsh -File cboard_chassis\tests\run_dm_tests.ps1
#
# 被测文件：application/dm_proto.c
# 覆盖：float 小端打包、MIT 位域、反馈解包（状态/ID/位置/温度）、寄存器读写信封、
#       位置阶跃判据、目标限幅。上板时序与 CAN 收发在 application/dm_bench.c。
#
$ErrorActionPreference = 'Stop'

$here = Split-Path -Parent $MyInvocation.MyCommand.Path
$src  = Join-Path (Split-Path -Parent $here) 'application'
$build = Join-Path $here 'build'
$test = Join-Path $here 'test_dm_proto.c'

$gcc = (Get-Command gcc -ErrorAction SilentlyContinue)
if (-not $gcc) {
    Write-Host '  找不到 gcc，跳过达妙纯逻辑自测' -ForegroundColor Yellow
    exit 2
}
$gcc = $gcc.Source

if (-not (Test-Path $build)) { New-Item -ItemType Directory -Force -Path $build | Out-Null }
$exe = Join-Path $build 'test_dm_proto.exe'

$gccArgs = @('-std=c99', '-Wall', '-Wextra', '-Werror', '-I', $src, $test,
             (Join-Path $src 'dm_proto.c'), '-o', $exe, '-lm')

Write-Host '--- 编译达妙 DM 编解码测试' -ForegroundColor Cyan
& $gcc @gccArgs
if ($LASTEXITCODE -ne 0) {
    Write-Host '  编译失败' -ForegroundColor Red
    exit 1
}

& $exe
if ($LASTEXITCODE -ne 0) {
    Write-Host 'RESULT: FAIL' -ForegroundColor Red
    exit 1
}

Write-Host 'RESULT: PASS' -ForegroundColor Green
exit 0