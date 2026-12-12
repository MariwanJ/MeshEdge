
@echo off
setlocal EnableExtensions

set "PROJECT=%~dp0MeshEdge.slnx"
set "LOG_DIR=%~dp0bin"

if not exist "%LOG_DIR%" mkdir "%LOG_DIR%"

REM Create timestamped log filename
set "LOG_FILE=%LOG_DIR%\build.log"

echo Building MeshEdge.slnx - Debug x64

REM Initialize Visual Studio environment
where msbuild >nul 2>&1
if errorlevel 1 (
    echo Initializing Visual Studio environment...

    set "VSWHERE=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe"

    if not exist "%VSWHERE%" (
        echo ERROR: Cannot find Visual Studio installation.
        exit /b 1
    )

    for /f "usebackq tokens=*" %%i in (`"%VSWHERE%" -latest -products * -property installationPath`) do (
        set "VS_PATH=%%i"
    )

    if not defined VS_PATH (
        echo ERROR: Visual Studio installation not found.
        exit /b 1
    )

    call "%VS_PATH%\Common7\Tools\VsDevCmd.bat" -arch=x64 -host_arch=x64

    if errorlevel 1 (
        echo ERROR: Failed to initialize Visual Studio environment.
        exit /b 1
    )
)

echo.
echo Starting build...
echo Log: %LOG_FILE%

msbuild "%PROJECT%" /p:Configuration=Debug /p:Platform=x64 /v:normal /fl /flp:"logfile=%LOG_FILE%;verbosity=normal"

set "BUILD_EXIT_CODE=%ERRORLEVEL%"

echo.
if not "%BUILD_EXIT_CODE%"=="0" (
    echo BUILD FAILED with exit code %BUILD_EXIT_CODE%
) else (
    echo BUILD SUCCEEDED
)

echo BUILD_EXIT_CODE=%BUILD_EXIT_CODE%>>"%LOG_FILE%"

REM --- NEW STEP: Explicitly copy the final executable to ensure visibility ---
if "%BUILD_EXIT_CODE%"=="0" (
    copy /y obj\Debug\MeshEdge.exe bin\Debug\MeshEdge.exe >nul 2>&1
)

exit /b %BUILD_EXIT_CODE%
