@echo off
REM Release build of MppiCpp.exe; CMakeLists.txt writes it into this folder.
REM Use Release for every run (Debug is ~20x slower).
if not exist build\CMakeCache.txt cmake -S . -B build
cmake --build build --config Release
