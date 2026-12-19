@echo off
setlocal

cd "%~p0"
call ./_initdemos.bat

echo.
echo To take interactive control, drag in the first window using any of the mouse buttons.
echo.

set r=mannequin

call g3d_cmp -win1 "-key o--J" -win5 "-key DmDe" ^
             data/%r%.points.ply results/%r%.recon.ply results/%r%.opt.ply results/%r%.sub0.ply ^
             results/%r%.sub2limit.ply -st data/%r%.s3d -key DmDeDb %G3D_ARGS%
