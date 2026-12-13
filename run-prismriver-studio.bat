@echo off
chcp 65001 >nul
setlocal
set JAR_PATH=%~dp0prismriver-studio\build\libs\prismriver-studio-0.3.0-SNAPSHOT.jar
if not exist "%JAR_PATH%" (
    echo [错误] 未找到调试台 JAR 文件: %JAR_PATH%
    echo 请先执行 gradlew.bat build 进行构建。
    pause
    exit /b 1
)

set JAVA_EXE=java
if exist "C:\Program Files\Microsoft\jdk-21.0.9.10-hotspot\bin\java.exe" (
    set "JAVA_EXE=C:\Program Files\Microsoft\jdk-21.0.9.10-hotspot\bin\java.exe"
) else if defined JAVA_HOME if exist "%JAVA_HOME%\bin\java.exe" (
    set "JAVA_EXE=%JAVA_HOME%\bin\java.exe"
)

"%JAVA_EXE%" -jar "%JAR_PATH%"
set "RESULT=%ERRORLEVEL%"
if not "%RESULT%"=="0" pause
endlocal & exit /b %RESULT%
