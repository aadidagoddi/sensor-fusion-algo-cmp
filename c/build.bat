@echo off
rem Build the sensorfusion C filters into a 64-bit DLL using MSVC.
rem Output: c\build\sensorfusion.dll  (loadable by 64-bit Python via ctypes).
rem
rem NOTE: paths containing "(x86)" have literal parens, so we never put them
rem inside an if(...) / for(...) block -- every test below is a single-line,
rem quoted `if exist`.
setlocal
set "HERE=%~dp0"
set "PF86=%ProgramFiles(x86)%"
set "PF=%ProgramFiles%"

rem Candidate vcvars64.bat locations, checked in order.
set "C1=%PF86%\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat"
set "C2=%PF%\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat"
set "C3=%PF%\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat"
set "C4=%PF%\Microsoft Visual Studio\2022\Professional\VC\Auxiliary\Build\vcvars64.bat"
set "C5=%PF%\Microsoft Visual Studio\2022\Enterprise\VC\Auxiliary\Build\vcvars64.bat"

set "VCVARS="
if exist "%C1%" set "VCVARS=%C1%"
if not defined VCVARS if exist "%C2%" set "VCVARS=%C2%"
if not defined VCVARS if exist "%C3%" set "VCVARS=%C3%"
if not defined VCVARS if exist "%C4%" set "VCVARS=%C4%"
if not defined VCVARS if exist "%C5%" set "VCVARS=%C5%"

if not defined VCVARS goto novcvars
call "%VCVARS%"
if errorlevel 1 goto novcvars

if not exist "%HERE%build" mkdir "%HERE%build"
cl /nologo /O2 /fp:fast /LD "%HERE%complementary.c" "%HERE%madgwick.c" "%HERE%ekf.c" /Fo:"%HERE%build\\" /Fe:"%HERE%build\sensorfusion.dll"
set "RC=%ERRORLEVEL%"
if not "%RC%"=="0" echo Build FAILED with code %RC% & exit /b %RC%
echo Built "%HERE%build\sensorfusion.dll"

rem Standalone pure-C benchmark (optional; ignore failure).
cl /nologo /O2 /fp:fast "%HERE%benchmark.c" "%HERE%complementary.c" "%HERE%madgwick.c" "%HERE%ekf.c" /Fo:"%HERE%build\\" /Fe:"%HERE%build\sensorfusion_bench.exe" >nul
if "%ERRORLEVEL%"=="0" echo Built "%HERE%build\sensorfusion_bench.exe"
exit /b 0

:novcvars
echo ERROR: could not find vcvars64.bat. Edit c\build.bat candidate paths.
exit /b 1
