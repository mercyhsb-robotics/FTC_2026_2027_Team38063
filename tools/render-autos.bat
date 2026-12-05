@echo off
rem Redraws docs\autos (index.html plus one SVG per route and alliance) from the route code.
rem Compiles only the plain-Java config/ and logic/ sources with javac into a temp folder and runs RenderRoutesMain.
rem Needs only a JDK 8 or newer: no Gradle, Android SDK or robot.
rem Usage: tools\render-autos.bat [output folder]           print style (default: docs\autos)
rem        tools\render-autos.bat --debug [output folder]   programmer pictures with findings (default: build\autos-debug, not committed)
setlocal EnableExtensions

rem Work from the repo root, wherever the script is started from.
cd /d "%~dp0.."
if errorlevel 1 (
    echo Cannot change to the repository root.
    exit /b 1
)

set "SRC=TeamCode\src\main\java"
set "MAIN_CLASS=org.firstinspires.ftc.teamcode.logic.render.RenderRoutesMain"
set "MAIN_FILE=%SRC%\org\firstinspires\ftc\teamcode\logic\render\RenderRoutesMain.java"

rem javac: from JAVA_HOME if it has one, else from the PATH.
set "JAVAC=javac"
set "JAVA=java"
if defined JAVA_HOME (
    if exist "%JAVA_HOME%\bin\javac.exe" (
        set "JAVAC=%JAVA_HOME%\bin\javac.exe"
        set "JAVA=%JAVA_HOME%\bin\java.exe"
    )
)
"%JAVAC%" -version >nul 2>&1
if errorlevel 1 (
    echo javac was not found. Install a JDK ^(8 or newer^) or set JAVA_HOME, then run this script again.
    exit /b 1
)

set "BUILD=%TEMP%\render-autos-%RANDOM%%RANDOM%"
mkdir "%BUILD%"
if errorlevel 1 (
    echo Cannot create the temporary folder %BUILD%.
    exit /b 1
)

"%JAVAC%" -encoding UTF-8 -nowarn -sourcepath "%SRC%" -d "%BUILD%" "%MAIN_FILE%"
if errorlevel 1 goto failed
"%JAVA%" -cp "%BUILD%" %MAIN_CLASS% %*
if errorlevel 1 goto failed

rmdir /s /q "%BUILD%"
exit /b 0

:failed
rmdir /s /q "%BUILD%"
exit /b 1
