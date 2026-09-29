@echo off
title PuppetEngine
echo.
echo  ======================================================
echo   PuppetEngine - Procedural Physics ^& Tactical TPS Sandbox
echo  ======================================================
echo.
echo  Controls:
echo    Mouse Move    : Free 360 Camera Look ^& Pinpoint Aim
echo    Left Click    : Shoot (Full-Auto Rifle) / Punch
echo    Right Click/E : Pick Up Weapon / Take Ammo / Throw Crate
echo    Q             : Drop Active Gun
echo    Mouse Scroll  : Cycle Weapons (Forward/Backward)
echo    + / - Buttons : Cycle Weapons (Next/Previous)
echo    1, 2, 3       : Select Weapon (1: Pistol, 2: Rifle, 3: Shotgun)
echo    V Key         : 3-Stage Camera Zoom (Close, Normal, Wide)
echo    R             : Reload Active Weapon
echo    WASD / Arrows : Run ^& Tactical Strafe
echo    SHIFT         : Sprint Boost
echo    SPACE         : Jump / Mid-air bicycle kick
echo    G             : Throw Frag Grenade
echo    H             : Toggle Ice Mode
echo    P             : Pause
echo    TAB           : Toggle Mouse Cursor Lock
echo    ESC           : Quit
echo.

where python >nul 2>&1
if errorlevel 1 (
  echo  ERROR: Python is not on PATH.
  echo  Install Python 3.10+ and try again.
  pause
  exit /b 1
)

python -c "import panda3d" >nul 2>&1
if errorlevel 1 (
  echo  Panda3D is missing. Installing from requirements.txt ...
  python -m pip install -r "%~dp0requirements.txt"
  if errorlevel 1 (
    echo  ERROR: Could not install panda3d. Run: pip install panda3d
    pause
    exit /b 1
  )
)

python "%~dp0main.py"
pause
