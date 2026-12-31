@echo off
chcp 65001 >nul
setlocal
set "URL=http://127.0.0.1:8765/customer.html"
powershell -NoProfile -Command "try { $r=Invoke-WebRequest -UseBasicParsing -Uri $env:URL -TimeoutSec 4; if ($r.Content -notmatch 'customer.js') {exit 1} } catch {exit 1}"
if errorlevel 1 (
  echo start_worker.bat을 먼저 실행하고 작업자 화면이 열린 뒤 다시 실행하세요.
  pause
  exit /b 1
)
for %%B in ("%ProgramFiles(x86)%\Microsoft\Edge\Application\msedge.exe" "%ProgramFiles%\Microsoft\Edge\Application\msedge.exe" "%ProgramFiles%\Google\Chrome\Application\chrome.exe" "%LocalAppData%\Google\Chrome\Application\chrome.exe") do (
  if exist "%%~B" (
    start "" "%%~B" --new-window "%URL%"
    exit /b 0
  )
)
start "" "%URL%"
