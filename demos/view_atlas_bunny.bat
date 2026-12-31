@echo off
setlocal

cd "%~p0"
call ./_initdemos.bat

set r=bunny_postfit

if not exist results\%r%.charts.ply (
  echo Error: The file results\%r%.charts.ply does not exist.
  echo Its creation by create_atlas_bunny.bat may have failed if the bash shell was absent.
  exit /b 1
)

echo.
echo The windows show the original mesh (691k faces), its simplification (12k faces), the charts of its texture
echo atlas, the mesh edges in the texture domain, the simplified mesh with its normal map, and this normal map.
echo To take interactive control, drag in the first window using any of the mouse buttons.
echo.

:: The normal map is shown on a square, which keeps its own viewpoint.  So, as in view_spherical_param_bunny.bat, the
:: window before it turns off its output, and the last window then returns to its viewpoint.
call g3d_cmp -win2 "-key De" -win4 "-key DU" -win5 "-key Dt -hwdelay .2 -hwkey O" ^
             -win6 "-texturemap results/%r%.normals.png -texturenormal 0 -texturelit 0 -key Dt" ^
             -win6 "-st data/imagesquare.s3d -hwdelay .4 -hwkey ," ^
             -win1 "-st atlas/views/%r%.s3d" -wino "-st atlas/views/%r%.s3d" ^
             results/bunny.postfit.ply results/%r%.simplified.ply results/%r%.charts.ply results/%r%.atlas.ply ^
             results/%r%.atlas.ply data/imagesquare.pm %G3D_ARGS%
