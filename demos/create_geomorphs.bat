@echo off
setlocal

cd "%~p0"
call ./_initdemos.bat

set r=standingblob

:: This is how the files were created from %r%.raw.m, a conversion of the *.ply file exported by Blender.
:: (The reductions remove slivers but preserve the creases.)
::   Filtermesh %r%.raw.m -gmerge -flip -triangulate -rmcompn 1 -fixvertices -fixfaces -nice ^
::     -lengthc -maxcrit .001 -reduce -inscribedc -normalized_maxcrit .00003 -reduce -renumber -angle 20 -mark ^
::     >data/%r%.orig.m
::   set OMP_NUM_THREADS=1
::   mesh_to_pm data/%r%.orig.m >data/%r%.pm
:: (One thread simplifies the planar regions first.)

FilterPM data/%r%.pm -geom_nfaces 10 -geom_nfaces 20 -geom_nfaces 40 -geom_nfaces 80 -geom_nfaces 160 ^
         -geom_nfaces 320 -geom_nfaces 640 -geom_nfaces 1280 -geom_nfaces 2560 -geom_nfaces 5000 ^
         -geom_nfaces 10000 -geom_nfaces 20000 >results/%r%.geomorphs

echo.
echo Use view_geomorphs.bat to view the resulting geomorphs.
echo.
