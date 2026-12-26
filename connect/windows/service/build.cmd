@echo off
rem  Build the vwifi-connect Windows service (vwifi-connect.exe).
rem
rem  It links the SAME portable device core that QEMU and the test
rem  harness build: devices/vwifi/src/vwifi_device.c + vwifi_crypto.c.
rem
rem  clang-cl is preferred over cl: the core is written to gcc/clang and
rem  uses a few GNU-isms (statement expressions, __typeof__). clang-cl
rem  accepts them and still emits MSVC-ABI objects. Pass "cl" as arg 1 to
rem  force the Microsoft compiler (expect portability fixups in the core).
rem
rem  Run from a Visual Studio / EWDK x64 build prompt (for the CRT + SDK).

setlocal
set HERE=%~dp0
set ABI=%HERE%..\..\..\abi
set CORE=%HERE%..\..\..\devices\vwifi\src
set TRANS=%HERE%..

set CCOMP=clang-cl
if /I "%~1"=="cl" set CCOMP=cl

set INC=/I"%TRANS%" /I"%ABI%" /I"%CORE%" /I"%HERE%"
set SRC="%HERE%vwifi_connect.c" "%HERE%backend_win.c" "%CORE%\vwifi_device.c" "%CORE%\vwifi_crypto.c"

echo Compiler: %CCOMP%
%CCOMP% /nologo /W3 /O2 /MD /std:c11 %INC% %SRC% ^
    /Fe"%HERE%vwifi-connect.exe" ^
    /link ws2_32.lib

if errorlevel 1 (
    echo BUILD FAILED
    exit /b 1
)
echo Built %HERE%vwifi-connect.exe
endlocal
