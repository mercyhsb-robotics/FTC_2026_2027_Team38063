@echo off
rem Prints the start-shortcut table: per route family, the best legal start (rule G304) and the seconds it saves vs tile B1 or C1.
rem Compiles only the plain-Java config/ and logic/ sources with javac into a temp folder and runs StartShortcuts. Takes a few minutes.
rem Usage: tools\start-shortcuts.bat [family id]   (default: all families)
rem Family ids: shoot_park, shoot_garden, shoot_flower, partner_park, partner_flower, leave_park. Needs only a JDK 8 or newer.
setlocal EnableExtensions

rem Work from the repo root, wherever the script is started from.
cd /d "%~dp0.."
if errorlevel 1 (
    echo Cannot change to the repository root.
    exit /b 1
)

set "SRC=TeamCode\src\main\java"
set "MAIN_CLASS=org.firstinspires.ftc.teamcode.logic.routes.StartShortcuts"
set "MAIN_FILE=%SRC%\org\firstinspires\ftc\teamcode\logic\routes\StartShortcuts.java"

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

set "BUILD=%TEMP%\start-shortcuts-%RANDOM%%RANDOM%"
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
