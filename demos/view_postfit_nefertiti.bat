@echo off
setlocal

cd "%~p0"
call ./_initdemos.bat

echo.
echo The windows show the points, the PoissonRecon surface, the refitted surface, its simplification, and the
echo ground truth.  To take interactive control, drag in the first window using any of the mouse buttons.
echo.

set r=nefertiti_100k

call g3d_cmp data/%r%.points.ply data/%r%.poisson.ply results/%r%.postfit.ply results/%r%.simplified.ply ^
             data/%r%.truth.ply -st data/%r%.s3d -key Db -thickpoint 1 %G3D_ARGS%
