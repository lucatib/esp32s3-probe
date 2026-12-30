# Compila ed esegue le prove sul PC con il g++ di MSYS2 (ambiente ucrt64).
param([string]$Msys = 'C:\Workspace\msys64')
$root = Split-Path $PSScriptRoot
$env:PATH = "$Msys\ucrt64\bin;$env:PATH"
New-Item -ItemType Directory -Force "$PSScriptRoot\build" | Out-Null
& g++ -std=gnu++17 -O1 -g -Wall -Wextra -static -DPROBE_HOST -I "$root\src" -I $PSScriptRoot `
  "$root\src\dap.cpp" "$root\src\jlink.cpp" "$root\src\pic18.cpp" "$root\src\gdb.cpp" "$PSScriptRoot\sim.cpp" "$PSScriptRoot\test_main.cpp" `
  -o "$PSScriptRoot\build\probe_sim.exe" -lws2_32
if ($LASTEXITCODE) { exit $LASTEXITCODE }
& "$PSScriptRoot\build\probe_sim.exe"
exit $LASTEXITCODE
