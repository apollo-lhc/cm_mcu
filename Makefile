
include ./makedefs

ifdef REV1
$(error "REV1 is no longer supported")
endif
ifndef REV2
ifndef REV3
REV3=1
export REV3
endif
endif

# make sure only one of REV2, REV3 is defined
ifeq ($(words $(REV2) $(REV3)),0)
$(error "No Revision defined")
else ifneq ($(words $(REV2) $(REV3)),1)
$(error "Multiple Revisions defined")
endif


DIRS=projects 
DIRSCLEAN=$(addsuffix .clean,$(DIRS))

all:  check-and-reinit-submodules $(DIRS) 

$(DIRS):
	@$(MAKE) -C $@

clean: $(DIRSCLEAN)


$(DIRSCLEAN): %.clean:
	@$(MAKE) -C $* clean

check-and-reinit-submodules:
	@if git submodule status | egrep -q '^[-]|^[+]' ; then \
            echo "INFO: Need to reinitialize git submodules"; \
            git submodule update --init; \
	fi

release:
	@$(MAKE) -C projects/cm_mcu release
	@if [ 'x${VERBOSE}' = x ]; then \
		echo "  SH    make_release_xml_tgz.sh"; \
	else \
		echo "  ./make_release_xml_tgz.sh"; \
	fi
	@./make_release_xml_tgz.sh

check-for-pr: format
	@if [ 'x${VERBOSE}' = x ]; then \
		echo "  SH build_all.sh"; \
	else \
		echo "  ./build_all.sh"; \
	fi
	@./build_all.sh


# 2nd dollar sign in grep command is to pass along a single dollar sign to egrep itself
format:
	@if [ 'x${VERBOSE}' = x ]; then \
		echo "  PY run-clang-format"; \
	else \
		echo "  run-clang-format.py $(shell git diff --diff-filter=AM --name-only master | egrep '\.[ch]$$')"; \
	fi
	@run-clang-format.py $(shell git diff --diff-filter=AM --name-only master | egrep '\.[ch]$$')

format-apply:
	@if [ 'x${VERBOSE}' = x ]; then \
		echo "  PY run-clang-format -i"; \
	else \
		echo "  run-clang-format.py -i $(shell git diff --diff-filter=AM --name-only master | egrep '\.[ch]$$')"; \
	fi
	@run-clang-format.py -i $(shell git diff --diff-filter=AM --name-only master | egrep '\.[ch]$$')	

.PHONY: all clean $(DIRS) $(DIRSCLEAN) check-and-reinit-submodules
