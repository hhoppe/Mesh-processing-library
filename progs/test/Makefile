MeshRoot = ../..
include $(MeshRoot)/make/Makefile_defs

ifneq ($(CONFIG),all)  # For the rest of this file.

# The tests of the programs: each X_test.script runs programs of $(MeshRoot)/bin/$(CONFIG), which must already be
# built (the top-level "make progtest" builds them first), and hcheck compares its output with X_test.ref.
$(call assert_prepend_PATH,$(MeshRoot)/bin/$(CONFIG))

outputs = $(patsubst %.script,%.ou,$(wildcard *_test.script))

all: test

test: $(outputs)
	$(cmd_diffs_summary)

# A test reruns after a change of its script or reference, of any program, or of the build variant.
$(outputs): %.ou: %.script %.ref built_ou.$(build_variant) $(wildcard $(MeshRoot)/bin/$(CONFIG)/*)
	$(cmd_hcheck)

built_ou.$(build_variant):
	@rm -f $(outputs) $(outputs:%.ou=%.diff) built_ou.*
	@touch built_ou.$(build_variant)

depend $(make_dep):  # There are no sources, hence no dependencies.

mostlyclean clean deepclean:
	rm -f $(outputs) $(outputs:%.ou=%.diff) built_ou.*

phony_targets += all test depend mostlyclean clean deepclean
goal_patterns += $(make_dep) %.ou %.diff
.PHONY: $(phony_targets)
$(check_goals)

endif  # ifneq ($(CONFIG),all)
