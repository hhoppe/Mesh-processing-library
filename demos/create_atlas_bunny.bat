@echo off
setlocal

cd "%~p0"
call ./_initdemos.bat
set SHOW_TIMES=-1

:: Run the demo of atlas/README.md on its smallest model.

echo.
echo Downloading the original bunny mesh (13 MB).
echo.
Filterply https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/bunny.postfit.ply ^
  >results/bunny.postfit.ply

echo.
echo Creating a simplified mesh, with a texture atlas containing the normals of the original mesh.
echo Note: this step requires that bash be installed on the system.  (For instance, using Cygwin.)
echo.
bash -c "ORIGINAL_DIR=../results OUT=../results atlas/create_atlas_all.sh bunny_postfit"

echo.
echo Coloring the faces of the simplified mesh by chart.
echo.
set r=bunny_postfit
Filtermesh results/%r%.atlas.ply -colormatid -removekey uv -toply >results/%r%.charts.ply

echo.
echo Use view_atlas_bunny.bat to view the results.
echo.
