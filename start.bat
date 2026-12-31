@echo off
chcp 65001 >nul
cd /d "%~dp0"
set "PATH=%USERPROFILE%\.local\bin;%PATH%"

where uv >nul 2>nul
if errorlevel 1 (
  echo [1/3] 처음 한 번만: 설치 도구 uv를 받습니다.
  powershell -NoProfile -ExecutionPolicy Bypass -Command "irm https://astral.sh/uv/install.ps1 | iex"
)
where uv >nul 2>nul
if errorlevel 1 goto fail

echo [2/3] 필요한 프로그램을 확인합니다. 처음에는 받는 파일이 커서 오래 걸립니다.
uv sync --extra gpu
if errorlevel 1 goto fail

if not exist "src\vision\model.pt" (
  echo [3/3] AI 모델을 만듭니다.
  pushd src\vision
  uv run --no-sync python join_model.py
  popd
)
if not exist "src\vision\model.pt" goto fail

echo.
echo   1. 로봇으로 하기
echo   2. 로봇 없이 연습하기
echo.
choice /c 12 /n /m "번호를 누르세요: "
set "MODE=real"
if errorlevel 2 set "MODE="
cd src\app
uv run --no-sync python app.py %MODE%
pause
exit /b

:fail
echo.
echo 설치하지 못했습니다. 인터넷 연결을 확인하고 다시 실행하세요. 계속 안 되면 위에 나온 글을 찍어서 보내 주세요.
pause
exit /b 1
