# Builds cm-core.wasm with the pinned emsdk clang. Run tools/gun_lift.py first (core/gun_lowered.cpp).
# build_cm_core.ps1 EMSDK_DIR OUT_DIR
param([string]$Emsdk, [string]$Out)
$lib = "$Emsdk\upstream\emscripten\cache\sysroot\lib\wasm32-emscripten"
New-Item -ItemType Directory -Force $Out | Out-Null
& "$Emsdk\upstream\bin\clang++.exe" --target=wasm32 -msimd128 -mbulk-memory -nostdlib -ffreestanding -std=c++17 -O2 `
  -ffp-contract=off -fno-fast-math -fno-math-errno -fno-exceptions -fno-rtti -Wno-everything `
  "$PSScriptRoot\..\core\cm_core_wasm.cpp" "$lib\libc.a" "$lib\libcompiler_rt.a" `
  '-Wl,--no-entry' '-Wl,-z,stack-size=1048576' '-Wl,--stack-first' -o "$Out\cm-core.wasm"
if ($LASTEXITCODE) { exit $LASTEXITCODE }
"cm-core.wasm $((Get-Item "$Out\cm-core.wasm").Length) bytes sha256 $((Get-FileHash "$Out\cm-core.wasm").Hash.ToLower())"
