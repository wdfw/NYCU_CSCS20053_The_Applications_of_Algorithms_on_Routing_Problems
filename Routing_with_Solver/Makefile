BUILD_DIR := build
TARGET := bin/Lab3
TESTDIR := tescases
RESULTDIR := results
IMGDIR := images
TOOLDIR := tools
PYTHON ?= python3
JOBS ?= 2

CASES := $(basename $(notdir $(wildcard $(TESTDIR)/*.txt)))
TEST_TARGETS := $(addprefix test_,$(CASES))
SHOW_TARGETS := $(addprefix show_,$(CASES))

.PHONY: all clean $(TEST_TARGETS) $(SHOW_TARGETS)

all:
	CXX=g++ cmake -S . -B $(BUILD_DIR)
	+cmake --build $(BUILD_DIR) --parallel $(JOBS)

$(RESULTDIR) $(IMGDIR):
	mkdir -p $@

$(TEST_TARGETS): test_%: all $(TESTDIR)/%.txt | $(RESULTDIR)
	$(PYTHON) $(TOOLDIR)/run_case.py $(TESTDIR)/$*.txt $(RESULTDIR)/$*.out

$(SHOW_TARGETS): show_%: $(TOOLDIR)/plotter.py | $(IMGDIR)
	@test -f $(RESULTDIR)/$*.out || { echo "Missing $(RESULTDIR)/$*.out; run make test_$* first."; exit 1; }
	$(PYTHON) $(TOOLDIR)/plotter.py $(RESULTDIR)/$*.out --image $(IMGDIR)/$*.png

clean:
	rm -rf $(BUILD_DIR)
	rm -f $(TARGET)
