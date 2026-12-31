MeshRoot = ../..
include $(MeshRoot)/make/Makefile_defs

filtermesh_dir = $(MeshRoot)/progs/Filtermesh
extra_objs = $(foreach n,mikktspace,$(filtermesh_dir)/$(n).$(extobj))

include $(MeshRoot)/make/Makefile_prog

$(filtermesh_dir)/mikktspace.$(extobj): cpedantic = $(cxx_disable_all_warnings)
