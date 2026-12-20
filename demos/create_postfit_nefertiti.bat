@echo off
setlocal

cd "%~p0"
call ./_initdemos.bat

:: Refit a PoissonRecon reconstruction to its points, as in postfit/README.md, on a smaller version of its running
:: example: 100k points simulated from a 100k-face model of the bust of Nefertiti, and the PoissonRecon surface of
:: these points (simplified from 886k to 220k faces); see the headers of data/nefertiti_100k.*.ply.

set r=nefertiti_100k

echo.
echo Simplifying the PoissonRecon surface to half as many faces, which yields better-shaped triangles.
echo.
MeshToPm data/%r%.poisson.ply -fit 0 -trishapeafac 10 -nfaces 110000 -toply >results/%r%.half.ply

echo.
echo Refitting the mesh to the points (Meshfit -postfit).
echo.
:: The spring weight is fixed so that the results stay stable; it was estimated by a former Python script, and
:: "Meshfit -fi data/%r%.points.ply -mf results/%r%.half.ply -estimatevspring" now prints 6.76.
Meshfit -fi data/%r%.points.ply -mf results/%r%.half.ply -vspring 6.43 -postfit -toply >results/%r%.postfit.ply

echo.
echo Simplifying the refitted mesh, up to an rms distance of about 6e-5 of its diagonal.
echo.
MeshToPm results/%r%.postfit.ply -norfac 6 -maxqemdist 6e-5 -toply >results/%r%.simplified.ply

echo.
echo Comparing the surfaces with the ground truth (PSNR of the distances, nPSNR of the normals).
echo.
:: The saved outputs are compared against reference values by check_created_outputs.sh.
MeshDistance -mfile data/%r%.truth.ply -mfile data/%r%.poisson.ply -maxerror 1 -distance ^
  >results/%r%.poisson.approximation_error.txt 2>&1
MeshDistance -mfile data/%r%.truth.ply -mfile results/%r%.postfit.ply -maxerror 1 -distance ^
  >results/%r%.postfit.approximation_error.txt 2>&1
MeshDistance -mfile data/%r%.truth.ply -mfile results/%r%.simplified.ply -maxerror 1 -distance ^
  >results/%r%.simplified.approximation_error.txt 2>&1
for %%i in (poisson postfit simplified) do (
  echo %%i:
  findstr /b /c:"# PSNR" results\%r%.%%i.approximation_error.txt
)

echo.
echo Use view_postfit_nefertiti.bat to view the results.
echo.
