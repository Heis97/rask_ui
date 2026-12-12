@echo off
rem Сборка rask_ui.exe (Windows, Python 3.8+ с галочкой "tcl/tk" при установке)
cd /d "%~dp0"
python -m pip install --upgrade pyinstaller
python -m PyInstaller --noconfirm --onefile --windowed --name rask_ui rask_ui.py
echo.
echo Готово: dist\rask_ui.exe
pause
