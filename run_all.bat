@echo off
setlocal
cd /d "%~dp0"
where cmake >nul 2>nul || (echo CMake not found. Install: winget install --id Kitware.CMake -e & exit /b 1)
cmake -S . -B build_run || goto :fail
cmake --build build_run --config Release || goto :fail
ctest --test-dir build_run -C Release --output-on-failure || goto :fail
python -m unittest discover -s tests\sil -p "test_*.py" || goto :fail
pushd dashboard_visualizer
python -m unittest test_server || (popd & goto :fail)
popd
set "SUITE=build_run\Release\sitl_survivability_suite.exe"
if not exist "%SUITE%" set "SUITE=build_run\sitl_survivability_suite.exe"
"%SUITE%" || goto :fail
python -m pip install matplotlib && python tools\plot_blackbox.py sitl_stress_50k.bin -o docs\blackbox_plot.png --no-show
echo.
echo DONE. Report: docs\SITL_SURVIVABILITY_REPORT.md
pause
exit /b 0
:fail
echo FAILED - copy the error text above.
pause
exit /b 1
