MeshRoot = ../..
include $(MeshRoot)/make/Makefile_defs

meshtopm_dir = $(MeshRoot)/progs/MeshToPm
extra_objs = $(foreach n,EcolEval MeshInput MeshSimplifier PmBuild WorkMesh,$(meshtopm_dir)/$(n).$(extobj))

include $(MeshRoot)/make/Makefile_prog
