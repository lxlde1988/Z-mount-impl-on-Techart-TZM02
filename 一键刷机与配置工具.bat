@echo off
chcp 936 >nul 2>&1
setlocal EnableExtensions EnableDelayedExpansion
cd /d "%~dp0"
if errorlevel 1 goto DirFail

if not exist "tools\tzmflash.py" goto MissingFiles
if not exist "tools\tzmcfg.py" goto MissingFiles
if not exist "firmware\tzm02_release.bin" goto MissingFiles
goto CheckPython

:DirFail
echo [错误] 无法切换到工具所在目录，请将压缩包解压到常规文件夹后重试。
pause
exit /b 1

:MissingFiles
echo ============================================================================
echo   [错误] 当前目录下缺少必要的工具或固件文件！
echo ============================================================================
echo   当前工作目录: %CD%
echo   请确认已将发布压缩包【完整解压到文件夹】后再运行本工具：
echo     - 请勿直接在 ZIP 压缩包预览窗口中双击 .bat 文件！
echo     - 解压后目录中应包含 tools\ 与 firmware\ 文件夹。
echo ============================================================================
echo.
pause
exit /b 1

:CheckPython
set "PY="
set "PY_VER="
call :TryPython python
if defined PY goto PyOK
call :TryPython py -3
if defined PY goto PyOK
call :TryPython python3
if defined PY goto PyOK
for /d %%D in ("%LOCALAPPDATA%\Programs\Python\Python3*" "%ProgramFiles%\Python3*" "C:\Python3*") do if not defined PY if exist "%%~D\python.exe" call :TryPython "%%~D\python.exe"
if defined PY goto PyOK
echo ============================================================================
echo   [错误] 未检测到可用的 Python 3 运行环境 ^(需要 Python 3.7+^)！
echo ============================================================================
echo   1. 请访问 https://www.python.org/downloads/ 下载并安装 Python 3；
echo   2. 安装时请务必勾选底部的 "Add python.exe to PATH"；
echo   3. 如果已安装但仍提示此错误，请重启终端/电脑或确认不是微软商店空壳。
echo ============================================================================
echo.
pause
exit /b 1

:TryPython
set "CAND=%~1"
set "CAND_ARG=%~2"
if "%CAND%"=="" exit /b 1
if "%CAND_ARG%"=="" goto TryPythonNoArg
call "%CAND%" %CAND_ARG% -c "import sys, ctypes; raise SystemExit(0 if sys.version_info >= (3, 7) else 1)" >nul 2>&1
if errorlevel 1 exit /b 1
set "PY=call "%CAND%" %CAND_ARG%"
for /f "usebackq delims=" %%V in (`"%CAND%" %CAND_ARG% -V 2^>^&1`) do set "PY_VER=%%V"
exit /b 0
:TryPythonNoArg
call "%CAND%" -c "import sys, ctypes; raise SystemExit(0 if sys.version_info >= (3, 7) else 1)" >nul 2>&1
if errorlevel 1 exit /b 1
set "PY=call "%CAND%""
for /f "usebackq delims=" %%V in (`"%CAND%" -V 2^>^&1`) do set "PY_VER=%%V"
exit /b 0

:PyOK
if not defined PY_VER set "PY_VER=Python 3"

:Menu
cls
echo ============================================================================
echo   天工 TECHART TZM-02 ^(徕卡 M 转尼康 Z^) 开源固件 v2.1.4 一键刷机与配置工具
echo ============================================================================
echo   运行环境: %PY_VER%
echo   [安全提示] 1. 刷机前请务必将转接环从相机机身与镜头上拆下，仅接 USB 后盖！
echo              2. 每次刷写操作前，请先拔下 USB 线重新插上一次。
echo ----------------------------------------------------------------------------
echo   [1] 检查 TZM-02 USB 连接状态与当前版本号
echo   [2] 备份转接环内的原厂固件 ^(首次刷机前必做 -^> backup\my_stock_app_0x5000.bin^)
echo   [3] 查看当前固件内的 8 组手动镜头预设槽位
echo   [4] 修改指定槽位的镜头名称、焦距与最大光圈 ^(免编译直接改固件^)
echo   [5] 一键刷入 v2.1.4 开源正式版固件 ^(firmware\tzm02_release.bin^)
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
%PY% tools\tzmflash.py --check
if errorlevel 1 echo [提示] 未连接或识别失败，请检查 USB 线并重新拔插一次。
echo.
pause
goto Menu

:DoBackup
echo.
if not exist "backup" mkdir "backup"
if not exist "backup\my_stock_app_0x5000.bin" goto DoBackupRun
echo [提示] 已存在备份文件 backup\my_stock_app_0x5000.bin
set "ov="
set /p "ov=是否覆盖现有备份文件？[y/N]: "
if /i not "!ov!"=="y" goto Menu
:DoBackupRun
echo 正在从 TZM-02 导出 0x5000 应用层固件备份...
%PY% tools\tzmflash.py --dump 0x5000:0x5014 -o backup\my_stock_app_0x5000.bin
if errorlevel 1 goto DoBackupFail
echo.
echo [完成] 请妥善保管 backup\my_stock_app_0x5000.bin！
pause
goto Menu
:DoBackupFail
echo.
echo [失败] 原厂固件导出失败！请确认转接环仅连接 USB 后盖并重试。
pause
goto Menu

:DoListLens
echo.
%PY% tools\tzmcfg.py firmware\tzm02_release.bin
echo.
pause
goto Menu

:DoEditLens
echo.
%PY% tools\tzmcfg.py firmware\tzm02_release.bin
if errorlevel 1 goto DoEditFail
echo ----------------------------------------------------------------------------
echo [说明] 机身波轮范围固定为 f/1.0~f/8.0^(f/1.0 为手动微距，f/6.3/7.1/8.0 为快捷键^)，此处 fstop 保存在槽位元数据。
set "slot="
set /p "slot=请输入要修改的槽位编号 [0-7，默认 0]: "
if "!slot!"=="" set "slot=0"
set "focal="
set /p "focal=请输入镜头焦距 mm ^(例如 58 或 35 或 50，留空跳过^): "
set "fstop="
set /p "fstop=请输入镜头最大光圈 ^(例如 2.0 或 1.4 或 2.8，留空跳过^): "
set "lname="
set /p "lname=请输入 EXIF 显示镜头名称 ^(英文/数字，例如 Helios-44 58mm f/2，留空跳过^): "
set "ARGS=--slot !slot!"
if not "!focal!"=="" set "ARGS=!ARGS! --focal !focal!"
if not "!fstop!"=="" set "ARGS=!ARGS! --fstop !fstop!"
if not "!lname!"=="" set "ARGS=!ARGS! --name ^"!lname!^""
echo.
%PY% tools\tzmcfg.py firmware\tzm02_release.bin !ARGS!
if errorlevel 1 goto DoEditFail
echo.
echo [提示] 镜头预设已写入 firmware\tzm02_release.bin，请返回菜单选择 [5] 刷入转接环。
pause
goto Menu
:DoEditFail
echo.
echo [失败] 修改未保存，请检查输入参数格式（如焦距/光圈应为数字，名称建议不超过 63 字节）。
pause
goto Menu

:DoFlashRelease
echo.
echo [准备刷入] firmware\tzm02_release.bin ^(v2.1.4 零闪存损耗正式版，含 f/1.0 手动微距档与静默对焦优化^)
echo 请确认刚拔插过一次 USB 线 ^(即显示的版本号不是 0.0.0^)。
%PY% tools\tzmflash.py firmware\tzm02_release.bin --declare-version 2.1.4
if errorlevel 1 echo [失败] 刷写未完成，若版本号显示 0.0.0 请重新拔插 USB 线后重试。
echo.
pause
goto Menu

:DoRestoreStock
echo.
if not exist "backup\my_stock_app_0x5000.bin" goto DoRestoreMissing
echo [准备恢复] backup\my_stock_app_0x5000.bin ^(回退至原厂 v1.3.0^)
%PY% tools\tzmflash.py backup\my_stock_app_0x5000.bin --declare-version 1.3.0
if errorlevel 1 echo [失败] 恢复未完成，若版本号显示 0.0.0 请重新拔插 USB 线后重试。
echo.
pause
goto Menu
:DoRestoreMissing
echo [错误] 未找到 backup\my_stock_app_0x5000.bin 备份文件！
pause
goto Menu
