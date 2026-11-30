BUILD_DIR := build
TARGET := bin/router
TESTDIR := tescases
RESULTDIR := results
IMGDIR := images
TOOLDIR := tools
PYTHON ?= python3
JOBS ?= 2

CASES := $(basename $(notdir $(wildcard $(TESTDIR)/*.gr)))
TEST_TARGETS := $(addprefix test_,$(CASES))
SHOW_TARGETS := $(addprefix show_,$(CASES))
VERIFY_TARGETS := $(addprefix verify_,$(CASES))

.PHONY: all clean $(TEST_TARGETS) $(SHOW_TARGETS) $(VERIFY_TARGETS)

all:
	CC=gcc CXX=g++ cmake -S . -B $(BUILD_DIR)
	+cmake --build $(BUILD_DIR) --parallel $(JOBS)

$(RESULTDIR) $(IMGDIR):
	mkdir -p $@

$(TEST_TARGETS): test_%: all $(TESTDIR)/%.gr | $(RESULTDIR)
	./$(TARGET) $(TESTDIR)/$*.gr $(RESULTDIR)/$*.out

$(SHOW_TARGETS): show_%: $(TESTDIR)/%.gr $(TOOLDIR)/plotter.py | $(IMGDIR)
	@test -f $(RESULTDIR)/$*.out || { echo "Missing $(RESULTDIR)/$*.out; run make test_$* first."; exit 1; }
	$(PYTHON) $(TOOLDIR)/plotter.py $(TESTDIR)/$*.gr $(RESULTDIR)/$*.out --image $(IMGDIR)/$*.png

$(VERIFY_TARGETS): verify_%: $(TESTDIR)/%.gr $(TOOLDIR)/verifier.py
	@test -f $(RESULTDIR)/$*.out || { echo "Missing $(RESULTDIR)/$*.out; run make test_$* first."; exit 1; }
	$(PYTHON) $(TOOLDIR)/verifier.py $(TESTDIR)/$*.gr $(RESULTDIR)/$*.out

clean:
	rm -rf $(BUILD_DIR)
	rm -f $(TARGET)
