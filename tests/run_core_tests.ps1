$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
$tmp = Join-Path $env:TEMP ('smartcar-tests-' + [guid]::NewGuid())
New-Item -ItemType Directory -Path $tmp | Out-Null
Copy-Item -LiteralPath (Join-Path $PSScriptRoot 'core_test.c.txt') -Destination "$tmp\test.c"
& gcc -std=c99 -Wall -Wextra -Werror "-I$root\code" "$tmp\test.c" "$root\code\sc_route.c" "$root\code\sc_control.c" "$root\code\sc_serial.c" -lm -o "$tmp\test.exe"
if ($LASTEXITCODE -ne 0) { throw 'Core build failed' }
& "$tmp\test.exe"
if ($LASTEXITCODE -ne 0) { throw 'Core tests failed' }
# Simulated board: use copies of source so the actual firmware keeps its locks disabled.
Copy-Item "$root\code\sc_*.c","$root\code\sc_*.h" $tmp
$config=Join-Path $tmp 'sc_config.h'
$s=[IO.File]::ReadAllText($config).Replace('#define SC_MOTOR_ENABLE 0','#define SC_MOTOR_ENABLE 1').Replace('#define SC_RC_OVERRIDE_ENABLE 0','#define SC_RC_OVERRIDE_ENABLE 1')
[IO.File]::WriteAllText($config,$s)
Copy-Item -LiteralPath (Join-Path $PSScriptRoot 'app_test.c.txt') -Destination "$tmp\app_test.c"
& gcc -std=c99 -Wall -Wextra -Werror "-I$tmp" "$tmp\app_test.c" "$tmp\sc_app.c" "$tmp\sc_route.c" "$tmp\sc_control.c" "$tmp\sc_serial.c" -lm -o "$tmp\app_test.exe"
if ($LASTEXITCODE -ne 0) { throw 'App build failed' }
& "$tmp\app_test.exe"
if ($LASTEXITCODE -ne 0) { throw 'App tests failed' }