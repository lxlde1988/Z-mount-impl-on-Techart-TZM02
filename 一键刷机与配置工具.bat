@echo off
chcp 65001 >nul
setlocal EnableDelayedExpansion
cd /d "%~dp0"

:CheckPython
python --version >nul 2>&1
if errorlevel 1 (
    echo [错误] 未检测到 Python 环境！请先安装 Python 3 ^(https://www.python.org/^) 并勾选 "Add Python to PATH"。
    pause
    exit /b 1
)

:Menu
cls
echo ============================================================================
echo   天工 TECHART TZM-02 ^(徕卡 M 转尼康 Z^) 开源固件 v2.1.2 一键刷机与配置工具
echo ============================================================================
echo   [安全提示] 1. 刷机前请务必将转接环从相机机身与镜头上拆下，仅接 USB 后盖！
echo              2. 每次刷写操作前，请先拔下 USB 线重新插上一次。
echo ----------------------------------------------------------------------------
echo   [1] 检查 TZM-02 USB 连接状态与当前版本号
echo   [2] 备份转接环内的原厂固件 ^(首次刷机前必做 -> backup\my_stock_app_0x5000.bin^)
echo   [3] 查看当前固件内的 8 组手动镜头预设槽位
echo   [4] 修改指定槽位的镜头名称、焦距与最大光圈 ^(免编译直接改固件^)
echo   [5] 一键刷入 v2.1.2 开源正式版固件 ^(firmware\tzm02_release.bin^)
echo   [6] 一键恢复已备份的原厂固件 ^(backup\my_stock_app_0x5000.bin^)
echo   [0] 退出
echo ============================================================================
set "choice="
set /p "choice=请输入选项数字 [0-6] 并回车: "

if "%choice%"=="1" goto DoCheck
if "%choice%"=="2" goto DoBackup
if "%choice%"=="3" goto DoListLens
if "%choice%"=="4" goto DoEditLens
if "%choice%"=="5" goto DoFlashRelease
if "%choice%"=="6" goto DoRestoreStock
if "%choice%"=="0" exit /b 0
goto Menu

:DoCheck
echo.
python tools\tzmflash.py --check
echo.
pause
goto Menu

:DoBackup
echo.
if not exist backup mkdir backup
if exist backup\my_stock_app_0x5000.bin (
    echo [提示] 已存在备份文件 backup\my_stock_app_0x5000.bin
    set /p "ov=是否覆盖现有备份文件？[y/N]: "
    if /i not "!ov!"=="y" goto Menu
)
echo 正在从 TZM-02 导出 0x5000 应用层固件备份...
python tools\tzmflash.py --dump 0x5000:0x5014 -o backup\my_stock_app_0x5000.bin
echo.
echo [完成] 请妥善保管 backup\my_stock_app_0x5000.bin！
pause
goto Menu

:DoListLens
echo.
python tools\tzmcfg.py firmware\tzm02_release.bin
echo.
pause
goto Menu

:DoEditLens
echo.
python tools\tzmcfg.py firmware\tzm02_release.bin
echo ----------------------------------------------------------------------------
set /p "slot=请输入要修改的槽位编号 [0-7，默认 0]: "
if "!slot!"=="" set "slot=0"
set /p "focal=请输入镜头焦距 mm ^(例如 58 或 35 或 50^): "
set /p "fstop=请输入镜头最大光圈 ^(例如 2.0 或 1.4 或 2.8^): "
set /p "lname=请输入 EXIF 显示镜头名称 ^(英文/数字，例如 Helios-44 58mm f/2^): "
echo.
python tools\tzmcfg.py firmware\tzm02_release.bin --slot !slot! --focal !focal! --fstop !fstop! --name "!lname!"
echo.
echo [提示] 镜头预设已写入 firmware\tzm02_release.bin，请返回菜单选择 [5] 刷入转接环。
pause
goto Menu

:DoFlashRelease
echo.
echo [准备刷入] firmware\tzm02_release.bin ^(v2.1.2 零闪存损耗正式版^)
echo 请确认刚拔插过一次 USB 线 ^(即显示的版本号不是 0.0.0^)。
python tools\tzmflash.py firmware\tzm02_release.bin --declare-version 2.1.2
echo.
pause
goto Menu

:DoRestoreStock
echo.
if not exist backup\my_stock_app_0x5000.bin (
    echo [错误] 未找到 backup\my_stock_app_0x5000.bin 备份文件！
    pause
    goto Menu
)
echo [准备恢复] backup\my_stock_app_0x5000.bin ^(回退至原厂 v1.3.0^)
python tools\tzmflash.py backup\my_stock_app_0x5000.bin --declare-version 1.3.0
echo.
pause
goto Menu
