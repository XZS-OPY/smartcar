$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
$tmp = Join-Path $env:TEMP ('smartcar-tests-' + [guid]::NewGuid())
New-Item -ItemType Directory -Path $tmp | Out-Null
$common = @("$root\code\sc_route.c", "$root\code\sc_control.c", "$root\code\sc_serial.c")
# Board test provides the hardware mocks before including sc_board.c.
New-Item -ItemType File -Path (Join-Path $tmp 'zf_common_headfile.h') | Out-Null
foreach ($name in 'core', 'app', 'board') {
    $source = Join-Path $tmp "$name.c"
    $exe = Join-Path $tmp "$name.exe"
    Copy-Item -LiteralPath (Join-Path $PSScriptRoot "${name}_test.c.txt") -Destination $source
    $files = @($source) + $common
    if ($name -eq 'app') { $files += "$root\code\sc_app.c" }
    & gcc -std=c99 -Wall -Wextra -Werror -O2 "-I$tmp" "-I$root\code" @files -lm -o $exe
    if ($LASTEXITCODE -ne 0) { throw "$name build failed" }
    & $exe
    if ($LASTEXITCODE -ne 0) { throw "$name tests failed" }
}
