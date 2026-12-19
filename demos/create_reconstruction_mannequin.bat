@echo off
setlocal

cd "%~p0"
call ./_initdemos.bat

:: Reconstruct the surface in three phases (Recon, Meshfit, and Subdivfit), reading the points from a PLY file and
:: writing the meshes as PLY files (whereas create_reconstruction_animated.bat uses *.pts points and *.m meshes).
set RECON_ROOT=mannequin
set RECON_PTS=data/mannequin.points.ply
set RECON_RESULTS=results
set RECON_MESH_EXT=ply
set RECON_SAMPLINGD=5.5
set "RECON_SUBDIVFIT_PARAMS=-csharp 8e-6"
call recon/recon_process.bat || exit /b 1

echo.
echo Use view_reconstruction_mannequin.bat to view the results.
echo.
